"""
================================================================================
 SHAFT FIT & LIFT PLACEMENT METHODOLOGY -- REFERENCE IMPLEMENTATION
 Schindler F3 lift range  (COPEX)
================================================================================

Implements the pipeline from the "Shaft Fit & Lift Placement Methodology"
document. Section headers below (PART N) match that document's Part numbers.

  PART 1  Data model (survey table, required-value formulas)
  PART 2  Depth axis solve      (X1, X3, X7)
  PART 3  FBIT / recess / coverage filtering on X5, X6
  PART 4  Lateral axis solve    (X2, X4, X5, X6)
  PART 6  Orchestration (Part 5's objective function is folded into 2 & 4)

--------------------------------------------------------------------------------
THE DEFICIENCY FLOOR -- the central concept this revision adds
--------------------------------------------------------------------------------
The prose document (and the first implementation) counted a column as deficient
whenever `delta < 0`, i.e. below its nominal required value. That is wrong for
two of the seven columns, and it silently produced wrong answers:

  X7  -- nominal required is TS, but BCL is exactly the spare depth that exists
         BELOW that nominal before the 25mm code running clearance is hit. So
         X7's real floor is -BCL, not 0. With a floor of 0, any push back
         immediately "breaks" X7, the objective refuses to spend the budget,
         and BCL becomes decorative: PUSH says 45mm are available and the
         solver never uses a single one of them. (Reproduced in
         test_shaft_fit.py::test_bcl_budget_is_actually_spendable.)
         With floor = -BCL, the constraint `s <= PUSH` and the objective agree
         by construction: delta_X7(s) = min_x7 - s >= -BCL  <=>  s <= PUSH.

  X5/X6 -- Part 3.3's pass line IS the floor. The old code used the pass line
         to decide which readings were "genuine", but then measured progress
         against 0. Two consequences: a level 3mm under the pass line was
         penalised until it recovered the full 20mm, and a level just OVER the
         pass line was frozen out of the objective entirely, so a lateral shift
         that pushed it back under went uncounted.

So each (column, level) carries a floor, and "deficient" means `delta < floor`.
For X1, X3, X2, X4 the floor is 0 and nothing changes.

--------------------------------------------------------------------------------
OTHER CORRECTIONS vs. the prose document
--------------------------------------------------------------------------------
1. RECESS CHECK (Part 3.2). The document phrases it as comparing a per-level
   post-shift X1/X3 value to FBIT+1. That doesn't hold dimensionally -- X1 is a
   ~1000mm+ reading, FBIT a ~0-100mm protrusion. What matches the original
   framing ("push the lift back bigger than FBIT+1mm") is comparing the SHIFT
   ITSELF to FBIT+1. That's `is_recessed()`.

2. LATERAL POST-CHECK (Part 4.3). If X2 and X4 both have a genuine need, they
   pull the single shared shift in opposite directions. Each can individually
   pass its own Omin/Zmin cap yet still not both be curable by the one shift
   the optimizer settles on. `solve_lateral()` post-checks after the search.

3. LIMIT WALL UNITS (Part 2.4). `must` is a SHIFT AMOUNT, so it must be derived
   from the limit wall's deficit (required - measured), not from its raw
   measured reading. The previous implementation assigned the raw reading
   (~1145mm) to `must` and compared it against `can` (~65mm), so Case B
   reported "doesn't fit" on every realistic project.

4. TIE-BREAKING. Ties on N(s) are now resolved explicitly: depth ties by the
   downstream lateral N (Part 5), then by smallest |shift|; lateral ties by
   smallest |shift|. Previously whichever candidate happened to be enumerated
   first won, which for the lateral search meant always the extreme -z_bound.

--------------------------------------------------------------------------------
KNOWN UNRESOLVED (needs field data, not code -- see doc Appendix B)
--------------------------------------------------------------------------------
* The X5/X6 required formula for non-standard frames. Direct substitution of
  W=120 into `wall_near - 450 - W - wall_far` gives -50; the field-confirmed
  answer is +90. This implementation reproduces 90 by applying the frame width
  as an OFFSET from the 50mm standard baseline. Direct substitution and the
  offset differ by 2*(W-50), i.e. the sign of the frame term in the base
  formula contradicts the offset. One of the two is wrong. 90 is the confirmed
  number, so the offset is what ships -- but the base formula should be
  re-derived from a drawing before this is trusted on a non-50mm frame other
  than the controller floor. See NONSTANDARD_FRAME_NOTE.
* Controller-floor frame DEPTH (front-back) is assumed 150mm, not measured.

NOTE ON Zmin/Omin ORIENTATION:
compute_zmin()/compute_omin() assume the Z-bracket sits on the SF1 side,
matching every worked example in this project. If a project has the mirrored
arrangement, swap SF1/SF2 -- and note "Zmin caps X4 / Omin caps X2" flips too.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Callable
import math

STEP = 0.5  # mm -- smallest iteration step (tied to shim/packer size & measurement precision)

DEPTH_COLUMNS = ("X1", "X3", "X7")
LATERAL_COLUMNS = ("X2", "X4", "X5", "X6")
ALL_COLUMNS = ("X1", "X2", "X3", "X4", "X5", "X6", "X7")

# direction(X): how a column's raw measured value changes as the shift increases.
# DEPTH shift: positive = push toward the BACK of the shaft.
DEPTH_DIRECTION = {"X1": +1, "X3": +1, "X7": -1}
# LATERAL shift: positive = push toward the OMEGA side, negative = toward the Z side.
LATERAL_DIRECTION = {"X2": +1, "X4": -1, "X5": +1, "X6": -1}

NONSTANDARD_FRAME_NOTE = (
    "Non-standard frame widths are applied as an offset from the 50mm baseline "
    "(reproduces the field-confirmed Required(120)=90). Direct substitution into "
    "the wall formula would give -50. Unresolved -- see module docstring."
)

Deltas = Dict[str, Dict[str, float]]
Floors = Dict[str, Dict[str, float]]


# ================================================================================
# PART 1 -- DATA MODEL
# ================================================================================

@dataclass
class DrawingConstants:
    """Nominal values taken directly from the Schindler layout drawing for one project."""
    TS: float     # shaft depth                                   -> X7 required, BCL
    TKSW: float   # front wall to CL of car guides                -> X1/X3 required, BCL
    TSW: float    # front wall to INTERNAL EDGE OF LANDING SILL   -> FBIT (different from TKSW!)
    TK2: float    # car depth component                          -> BCL
    SF1: float    # wall-to-rail clearance, Z side (drawing)      -> X2 required, Zmin
    SF2: float    # wall-to-rail clearance, Omega side (drawing)  -> X4 required
    SG: float     # counterweight tank centre-to-wall             -> Omin
    TG: float     # counterweight tank width                      -> Omin
    wall_near_X5: float
    wall_far_X5: float
    wall_near_X6: float
    wall_far_X6: float


@dataclass
class FrameProfile:
    """A door-frame type -- see methodology Appendix C (frame database).
    width = lateral dimension (feeds Required(X5/X6)); depth = front-back
    dimension (feeds FBIT). Not assumed square in general."""
    name: str
    width: float
    depth: float


STANDARD_FRAME = FrameProfile("Standard Landing Door", width=50.0, depth=50.0)
CONTROLLER_FRAME = FrameProfile("Controller Floor Frame", width=120.0, depth=150.0)


@dataclass
class LevelSurveyRow:
    level: str
    measured: Dict[str, float]                                    # column -> raw survey value
    frame_profile: FrameProfile = field(default_factory=lambda: STANDARD_FRAME)
    sill: float = 80.0                                            # installer field input -> FBIT


@dataclass
class LimitWall:
    """A non-cuttable wall on the depth axis (Part 2.4). Only one governing
    level is needed per project. `value` is the RAW MEASURED reading at that
    level; the required shift is derived from it (see correction 3)."""
    level: str
    columns: Tuple[str, ...]   # ('X1',) or ('X3',) or ('X1', 'X3')
    value: float


@dataclass
class SurveyTable:
    constants: DrawingConstants
    rows: List[LevelSurveyRow]
    depth_openings_cuttable: bool = True
    limit_wall: Optional[LimitWall] = None

    def required(self, column: str, frame: Optional[FrameProfile] = None) -> float:
        c = self.constants
        frame = frame or STANDARD_FRAME
        if column in ("X1", "X3"):
            return c.TKSW - 150
        if column == "X2":
            return c.SF1 + 31
        if column == "X4":
            return c.SF2 + 31
        if column in ("X5", "X6"):
            wall_near = c.wall_near_X5 if column == "X5" else c.wall_near_X6
            wall_far = c.wall_far_X5 if column == "X5" else c.wall_far_X6
            standard_required = wall_near - 450 - STANDARD_FRAME.width - wall_far
            return standard_required + (frame.width - STANDARD_FRAME.width)  # see NONSTANDARD_FRAME_NOTE
        if column == "X7":
            return c.TS
        raise ValueError(f"Unknown column {column}")

    def frame_for(self, column: str, row: LevelSurveyRow) -> FrameProfile:
        return row.frame_profile if column in ("X5", "X6") else STANDARD_FRAME

    def delta(self, column: str, row: LevelSurveyRow) -> float:
        return row.measured[column] - self.required(column, self.frame_for(column, row))

    def base_deltas(self) -> Deltas:
        """column -> level -> delta (measured - required), before any shift."""
        return {col: {row.level: self.delta(col, row) for row in self.rows}
                for col in ALL_COLUMNS}

    def row_by_level(self, level: str) -> LevelSurveyRow:
        for row in self.rows:
            if row.level == level:
                return row
        raise KeyError(level)


def frange(lo: float, hi: float, step: float = STEP) -> List[float]:
    """Inclusive float range, step-count based to avoid floating-point drift."""
    if hi < lo:
        raise ValueError(f"empty search range [{lo}, {hi}] -- caller must clamp bounds first")
    n_steps = int(round((hi - lo) / step))
    return [round(lo + i * step, 6) for i in range(n_steps + 1)]


def worst(deltas_for_column: Dict[str, float]) -> Tuple[Optional[str], float]:
    """(level, value) of the most negative (worst) delta. Empty -> (None, +inf)."""
    if not deltas_for_column:
        return None, math.inf
    level = min(deltas_for_column, key=lambda lv: deltas_for_column[lv])
    return level, deltas_for_column[level]


def need_from(value: float, floor: float = 0.0) -> float:
    """How far below its floor `value` sits. 0 if at or above the floor."""
    return max(0.0, floor - value)


def apply_shift(deltas: Deltas, columns, direction_map, shift: float) -> Deltas:
    """Returns a NEW deltas dict with the given columns adjusted by shift * direction."""
    new = {col: dict(vals) for col, vals in deltas.items()}
    for col in columns:
        for level in new[col]:
            new[col][level] = deltas[col][level] + direction_map[col] * shift
    return new


def count_deficient(deltas: Deltas, columns, floors: Floors) -> int:
    return sum(1 for col in columns for lv, v in deltas[col].items() if v < floors[col][lv])


def touched_pairs(deltas: Deltas, columns, floors: Floors) -> List[Tuple[str, str]]:
    return [(col, lv) for col in columns for lv, v in deltas[col].items()
            if v < floors[col][lv]]


def total_deficit(deltas: Deltas, columns, floors: Floors) -> float:
    """Sum of how far every deficient cell sits below its floor -- i.e. how much
    material actually has to come off. Used only as a tie-break: N(s) counts
    WALLS touched (the doc's priority), this counts millimetres on those walls.
    Part 5 says extra depth on an already-cut wall is free by comparison, which
    makes it exactly the right secondary criterion -- and it is what makes the
    doc's 'need >= can -> use the full budget' rule fall out automatically."""
    return sum(max(0.0, floors[col][lv] - v)
               for col in columns for lv, v in deltas[col].items())


# ================================================================================
# PART 3 -- FBIT & THE COVERAGE / RECESS ALLOWANCE
#          (defined before Part 2 because the floors feed both axes)
# ================================================================================

def compute_fbit(row: LevelSurveyRow, tsw: float) -> float:
    """Part 3.1. Uses TSW (front wall -> internal sill edge) -- NOT TKSW."""
    return (row.sill + row.frame_profile.depth) - tsw


def is_recessed(depth_shift: float, fbit: float) -> bool:
    """Part 3.2, corrected: compares the SHIFT ITSELF to FBIT+1."""
    return depth_shift >= fbit + 1


def pass_line(required_value: float, frame_width: float, recessed: bool) -> float:
    """Part 3.3, generalized. 15mm of the 20mm design budget is sacrificable;
    if recessed, up to half the frame width may additionally be covered."""
    if recessed:
        return required_value - 15 - frame_width / 2
    return required_value - 15


def compute_bcl(c: DrawingConstants) -> float:
    """Back Clearance -- Part 2.2. Spare depth below X7's nominal before the
    25mm code running clearance is reached."""
    return (c.TS - c.TKSW - c.TK2) - 25


def deficiency_floors(table: SurveyTable, depth_shift: Optional[float]) -> Floors:
    """The delta value below which each (column, level) counts as deficient.

    X1/X3/X2/X4 -> 0 (nominal is the hard line).
    X7          -> -BCL (the spare depth is legitimately spendable).
    X5/X6       -> pass line - required (Part 3.3 allowance, recess-dependent).

    `depth_shift` may be None while the depth axis is still being solved; the
    X5/X6 floors are then filled with the not-recessed (strictest) value. That
    is safe because X5/X6 are not depth columns and never enter N_depth.
    """
    bcl = compute_bcl(table.constants)
    floors: Floors = {col: {} for col in ALL_COLUMNS}
    for row in table.rows:
        for col in ALL_COLUMNS:
            if col == "X7":
                floors[col][row.level] = -bcl
            elif col in ("X5", "X6"):
                frame = row.frame_profile
                required = table.required(col, frame)
                recessed = (depth_shift is not None
                            and is_recessed(depth_shift, compute_fbit(row, table.constants.TSW)))
                floors[col][row.level] = pass_line(required, frame.width, recessed) - required
            else:
                floors[col][row.level] = 0.0
    return floors


def x5x6_status(table: SurveyTable, row: LevelSurveyRow, column: str,
                depth_shift: float) -> str:
    """'OK' / 'FALSE_POSITIVE' / 'GENUINE_DEFICIENCY' for one (X5 or X6, level).
    Reporting helper -- the solver uses deficiency_floors() directly."""
    delta = table.delta(column, row)
    if delta >= 0:
        return "OK"
    floor = deficiency_floors(table, depth_shift)[column][row.level]
    return "FALSE_POSITIVE" if delta >= floor else "GENUINE_DEFICIENCY"


# ================================================================================
# PART 2 -- DEPTH AXIS  (X1, X3, X7)
# ================================================================================

@dataclass
class DepthResult:
    fits: bool
    shift: Optional[float]      # positive = pushed back, negative = pulled forward
    forced: bool                # True if no search was needed
    n: Optional[int] = None
    touched: List[Tuple[str, str]] = field(default_factory=list)
    search_range: Optional[Tuple[float, float]] = None
    reason: str = ""


def solve_depth(table: SurveyTable,
                lateral_tiebreak_fn: Optional[Callable[[float], float]] = None) -> DepthResult:
    """
    Methodology Part 2 (Case A / Case B).

    lateral_tiebreak_fn: optional callable(depth_shift) -> best achievable
        lateral N if that depth shift were locked in. Used only to break ties
        between depth candidates with equal N_depth (Part 5's nested tie-break).
    """
    base = table.base_deltas()
    floors = deficiency_floors(table, depth_shift=None)

    _, min_x1 = worst(base["X1"])
    _, min_x3 = worst(base["X3"])
    _, min_x7 = worst(base["X7"])

    bcl = compute_bcl(table.constants)
    push = bcl + min_x7
    need = need_from(min(min_x1, min_x3))

    cuttable = table.depth_openings_cuttable
    lw = table.limit_wall
    use_limit_wall = (not cuttable) and lw is not None

    # ---- forced pull: rear code clearance already violated at nominal ----
    if push < 0:
        shift = push
        shifted = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, shift)
        if use_limit_wall:
            lw_reading = min(shifted[c][lw.level] for c in lw.columns)
            if lw_reading < 0:
                return DepthResult(False, None, True, reason=(
                    f"Forced pull of {shift:.1f}mm still leaves the limit wall "
                    f"({'/'.join(lw.columns)} @ level {lw.level}) at {lw_reading:.2f}mm "
                    f"-- doesn't fit."))
        return DepthResult(
            True, shift, True,
            n=count_deficient(shifted, DEPTH_COLUMNS, floors),
            touched=touched_pairs(shifted, DEPTH_COLUMNS, floors),
            search_range=(shift, shift),
            reason="Forced pull (rear 25mm running clearance is non-negotiable).")

    # ---- push available ----
    can = push
    must = 0.0
    if use_limit_wall:
        # CORRECTION 3: `must` is a shift amount, derived from the wall's deficit.
        lw_required = table.required(lw.columns[0])
        must = need_from(lw.value - lw_required)
        if can < must:
            return DepthResult(False, None, True, reason=(
                f"Limit wall ({'/'.join(lw.columns)} @ level {lw.level}) needs a "
                f"{must:.1f}mm push, but only {can:.1f}mm is available before the rear "
                f"clearance is breached -- doesn't fit."))
        if need < must:
            shift = must
            shifted = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, shift)
            return DepthResult(
                True, shift, True,
                n=count_deficient(shifted, DEPTH_COLUMNS, floors),
                touched=touched_pairs(shifted, DEPTH_COLUMNS, floors),
                search_range=(shift, shift),
                reason=f"need ({need:.1f}mm) < must ({must:.1f}mm) -- forced to exactly 'must'.")

    lo = must
    hi = max(lo, min(need, can))

    best_n: Optional[int] = None
    candidates: List[float] = []
    for s in frange(lo, hi):
        n = count_deficient(apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, s),
                            DEPTH_COLUMNS, floors)
        if best_n is None or n < best_n:
            best_n, candidates = n, [s]
        elif n == best_n:
            candidates.append(s)

    # CORRECTION 4: explicit tie-break ladder --
    #   1. N_depth (walls touched)          [already applied above]
    #   2. downstream lateral N             (Part 5's nested tie-break)
    #   3. total millimetres still to cut   (recovers "use the full budget")
    #   4. least physical movement
    def depth_key(s: float):
        shifted_s = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, s)
        deficit = total_deficit(shifted_s, DEPTH_COLUMNS, floors)
        lat = lateral_tiebreak_fn(s) if lateral_tiebreak_fn is not None else 0.0
        return (lat, deficit, abs(s))

    chosen = candidates[0] if len(candidates) == 1 else min(candidates, key=depth_key)

    shifted = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, chosen)
    return DepthResult(
        True, chosen, False,
        n=best_n,
        touched=touched_pairs(shifted, DEPTH_COLUMNS, floors),
        search_range=(lo, hi),
        reason=f"Optimized push of {chosen:.1f}mm (search range [{lo:.1f}, {hi:.1f}]).")


# ================================================================================
# PART 4 -- LATERAL AXIS  (X2, X4, X5, X6)
# ================================================================================

@dataclass
class LateralResult:
    fits: bool
    shift: Optional[float]            # positive = toward Omega, negative = toward Z
    n: Optional[int]
    touched: List[Tuple[str, str]] = field(default_factory=list)    # X2/X4 hard failures
    residual: List[Tuple[str, str]] = field(default_factory=list)   # remaining X5/X6 (non-fatal)
    search_range: Optional[Tuple[float, float]] = None
    reason: str = ""


def compute_zmin(c: DrawingConstants) -> float:
    """Cap on movement toward Z. See module docstring re: SF1/SF2 orientation."""
    return c.SF1 - 50


def compute_omin(c: DrawingConstants) -> float:
    """Cap on movement toward Omega (includes the 25mm counterweight run)."""
    return (c.SG - c.TG / 2) - 25


def solve_lateral(table: SurveyTable, base: Deltas, floors: Floors,
                  zmin: float, omin: float) -> LateralResult:
    """Methodology Part 4.3, with the Step 4 post-check."""
    _, min_x2 = worst(base["X2"])
    _, min_x4 = worst(base["X4"])
    need_x2 = need_from(min_x2)
    need_x4 = need_from(min_x4)

    # ---- Step 1: fast pre-check (necessary, not sufficient -- see Step 4) ----
    if need_x2 > omin:
        return LateralResult(False, None, None, reason=(
            f"X2 needs {need_x2:.1f}mm toward Omega but Omin is {omin:.1f}mm "
            f"(hardware hard limit, not cuttable)."))
    if need_x4 > zmin:
        return LateralResult(False, None, None, reason=(
            f"X4 needs {need_x4:.1f}mm toward Z but Zmin is {zmin:.1f}mm "
            f"(hardware hard limit, not cuttable)."))

    # X5/X6 needs are measured against their Part 3.3 floors, not against 0.
    def need_below_floor(col: str) -> float:
        return max([need_from(v, floors[col][lv]) for lv, v in base[col].items()] or [0.0])

    need_x5 = need_below_floor("X5")
    need_x6 = need_below_floor("X6")

    # ---- Step 2: range from the more-critical member of each pair, capped ----
    omega_bound = max(0.0, min(omin, max(need_x2, need_x5)))
    z_bound = max(0.0, min(zmin, max(need_x4, need_x6)))

    # ---- Step 3: N(s) search over all four lateral columns, each vs its floor ----
    def n_at(s: float) -> int:
        return count_deficient(
            apply_shift(base, LATERAL_COLUMNS, LATERAL_DIRECTION, s),
            LATERAL_COLUMNS, floors)

    best_n: Optional[int] = None
    candidates: List[float] = []
    for s in frange(-z_bound, omega_bound):
        n = n_at(s)
        if best_n is None or n < best_n:
            best_n, candidates = n, [s]
        elif n == best_n:
            candidates.append(s)
    # CORRECTION 4: tie-break by millimetres still to remove, then least movement.
    best_s = min(candidates, key=lambda s: (
        total_deficit(apply_shift(base, LATERAL_COLUMNS, LATERAL_DIRECTION, s),
                      LATERAL_COLUMNS, floors),
        abs(s)))

    shifted = apply_shift(base, LATERAL_COLUMNS, LATERAL_DIRECTION, best_s)
    rng = (-z_bound, omega_bound)

    # ---- Step 4: post-check -- X2/X4 are the only fit-breaking columns ----
    hard_fail = touched_pairs(shifted, ("X2", "X4"), floors)
    if hard_fail:
        return LateralResult(False, best_s, best_n, touched=hard_fail, search_range=rng,
            reason=("X2/X4 still deficient at the optimum -- opposite-direction conflict "
                    "between the two sides (Part 4.3 Step 4)."))

    residual = touched_pairs(shifted, ("X5", "X6"), floors)
    return LateralResult(True, best_s, best_n, residual=residual, search_range=rng,
        reason=f"Optimized lateral shift {best_s:+.1f}mm "
               f"(range [{-z_bound:.1f}, {omega_bound:+.1f}]).")


# ================================================================================
# PART 6 -- ORCHESTRATION
# ================================================================================

@dataclass
class FinalReport:
    fits: bool
    depth: DepthResult
    lateral: Optional[LateralResult] = None
    base_deltas: Optional[Deltas] = None
    final_deltas: Optional[Deltas] = None
    floors: Optional[Floors] = None
    summary: str = ""


def evaluate(table: SurveyTable) -> FinalReport:
    zmin = compute_zmin(table.constants)
    omin = compute_omin(table.constants)
    base = table.base_deltas()

    def lateral_for(depth_shift: float) -> LateralResult:
        floors = deficiency_floors(table, depth_shift)
        after_depth = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, depth_shift)
        return solve_lateral(table, after_depth, floors, zmin, omin)

    def tiebreak(depth_shift: float) -> float:
        r = lateral_for(depth_shift)
        return r.n if r.n is not None else math.inf

    depth = solve_depth(table, lateral_tiebreak_fn=tiebreak)
    if not depth.fits:
        return FinalReport(False, depth, None, base, None,
                           deficiency_floors(table, None),
                           summary=f"DOES NOT FIT at the depth-axis stage.\n  {depth.reason}")

    floors = deficiency_floors(table, depth.shift)
    after_depth = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, depth.shift)
    lateral = solve_lateral(table, after_depth, floors, zmin, omin)

    final = (apply_shift(after_depth, LATERAL_COLUMNS, LATERAL_DIRECTION, lateral.shift)
             if lateral.shift is not None else after_depth)

    if not lateral.fits:
        return FinalReport(False, depth, lateral, base, final, floors,
                           summary=f"DOES NOT FIT at the lateral-axis stage.\n  {lateral.reason}")

    lines = [
        "LIFT FITS.",
        f"  Depth shift:   {depth.shift:+.1f}mm  ({depth.reason})",
        f"  Lateral shift: {lateral.shift:+.1f}mm  ({lateral.reason})",
    ]
    if depth.touched:
        lines.append(f"  Depth openings to cut: {depth.touched}")
    lines.append(f"  Remaining X5/X6 work (non-fatal): {lateral.residual}"
                 if lateral.residual else "  No remaining modifications needed.")
    return FinalReport(True, depth, lateral, base, final, floors, summary="\n".join(lines))


# ================================================================================
# DEMO DATA
# ================================================================================

WATSON_ST_CONSTANTS = DrawingConstants(
    TS=2435, TKSW=1315, TSW=110, TK2=1050,
    SF1=51, SF2=260, SG=167, TG=106,
    wall_near_X5=624, wall_far_X5=104, wall_near_X6=624, wall_far_X6=104,
)


def demo_table() -> SurveyTable:
    """Illustrative synthetic survey -- NOT a transcription of real project data.

    Deliberately gives X2/X4 real slack. A survey that sits exactly on nominal
    laterally has ZERO freedom to move: any shift toward Omega immediately puts
    X4 under its floor and vice versa, so the lateral solve is frozen at 0 and
    tells you nothing. Real surveys have slack; demo data should too.
    """
    levels = ["10", "9", "8", "7", "6", "5", "4", "3", "2", "1", "G"]
    rows = []
    for i, lvl in enumerate(levels):
        wobble = (i % 3) - 1
        rows.append(LevelSurveyRow(
            level=lvl,
            measured={
                "X1": 1165 + wobble * 5 - (10 if lvl == "1" else 0),
                "X2": 82 + 40 + wobble * 3,
                "X3": 1165 + wobble * 3 - (11 if lvl == "2" else 0),
                "X4": 291 + 40 + wobble * 3,
                "X5": 20 + wobble * 2 - (18 if lvl == "3" else 0),
                "X6": 20 + wobble * 2,
                "X7": 2435 + wobble * 5 - (50 if lvl == "6" else 0),
            },
            frame_profile=CONTROLLER_FRAME if lvl == "10" else STANDARD_FRAME,
        ))
    return SurveyTable(constants=WATSON_ST_CONSTANTS, rows=rows,
                       depth_openings_cuttable=True)


if __name__ == "__main__":
    print(evaluate(demo_table()).summary)
