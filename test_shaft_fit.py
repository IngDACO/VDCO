"""
Test suite for shaft_fit_methodology.

Two groups:
  * HAND-VERIFIED CONSTANTS -- the figures confirmed by hand during the
    methodology sessions (BCL=45, Zmin=1, Omin=89, FBIT=20, Required(120)=90).
  * SOLVER BEHAVIOUR -- exercises solve_depth / solve_lateral / evaluate,
    including the branches the original self-test never reached: Case B
    (limit wall), the recessed branch, the X2/X4 opposite-direction conflict,
    and the BCL budget.

Run:  python -m pytest test_shaft_fit.py -q
 or:  python test_shaft_fit.py          (no pytest needed)
"""

import math
from shaft_fit_methodology import (
    DrawingConstants, FrameProfile, LevelSurveyRow, LimitWall, SurveyTable,
    STANDARD_FRAME, CONTROLLER_FRAME, WATSON_ST_CONSTANTS, demo_table,
    DEPTH_COLUMNS, DEPTH_DIRECTION, LATERAL_COLUMNS,
    compute_bcl, compute_zmin, compute_omin, compute_fbit, is_recessed,
    pass_line, deficiency_floors, apply_shift, count_deficient, frange,
    solve_depth, solve_lateral, evaluate,
)

C = WATSON_ST_CONSTANTS


def _row(level="A", x1=0, x3=0, x7=0, x2=0, x4=0, x5=0, x6=0,
         frame=STANDARD_FRAME, sill=80.0):
    """Row built from DELTAS relative to the standard-frame requirement."""
    t = SurveyTable(constants=C, rows=[])
    return LevelSurveyRow(level=level, frame_profile=frame, sill=sill, measured={
        "X1": t.required("X1") + x1,
        "X3": t.required("X3") + x3,
        "X7": t.required("X7") + x7,
        "X2": t.required("X2") + x2,
        "X4": t.required("X4") + x4,
        "X5": t.required("X5", frame) + x5,
        "X6": t.required("X6", frame) + x6,
    })


# ------------------------------------------------------------------ constants

def test_hand_verified_constants():
    assert compute_bcl(C) == 45
    assert compute_zmin(C) == 1
    assert compute_omin(C) == 89
    assert compute_fbit(LevelSurveyRow("T", {}, STANDARD_FRAME, sill=80), C.TSW) == 20

    t = SurveyTable(constants=C, rows=[])
    assert t.required("X1") == 1165
    assert t.required("X3") == 1165
    assert t.required("X2") == 82
    assert t.required("X4") == 291
    assert t.required("X5") == 20
    assert t.required("X7") == 2435
    assert t.required("X5", CONTROLLER_FRAME) == 90


def test_pass_lines():
    assert pass_line(20, 50, recessed=False) == 5      # the 5mm plumb minimum
    assert pass_line(20, 50, recessed=True) == -20     # 5 - 25mm of coverage
    assert pass_line(90, 120, recessed=False) == 75    # field-confirmed


def test_push_worked_example():
    """Doc Part 2.2: BCL=45, min X7 delta=-50 -> PUSH=-5."""
    assert compute_bcl(C) + (-50) == -5


# --------------------------------------------------------------------- floors

def test_x7_floor_is_minus_bcl():
    t = SurveyTable(constants=C, rows=[_row()])
    assert deficiency_floors(t, 0.0)["X7"]["A"] == -45


def test_x5x6_floor_follows_recess_state():
    t = SurveyTable(constants=C, rows=[_row()])
    assert deficiency_floors(t, depth_shift=0.0)["X5"]["A"] == -15     # not recessed
    assert deficiency_floors(t, depth_shift=21.0)["X5"]["A"] == -40    # recessed: -15 - 50/2


def test_recess_uses_the_shift_not_a_reading():
    fbit = compute_fbit(_row(), C.TSW)          # 20
    assert not is_recessed(20.0, fbit)
    assert is_recessed(21.0, fbit)


def test_controller_floor_never_recesses():
    """Doc 3.4: frame depth 150 -> FBIT 120, far beyond any realistic push."""
    fbit = compute_fbit(_row(frame=CONTROLLER_FRAME), C.TSW)
    assert fbit == 120
    assert not is_recessed(compute_bcl(C), fbit)


# ---------------------------------------------------------------- depth solve

def test_bcl_budget_is_actually_spendable():
    """REGRESSION. X1 is 20mm short, X7 sits exactly at nominal so the whole
    45mm of BCL is available. The lift must be pushed back 20mm and nothing
    should need cutting. The pre-fix code returned shift=0 and left X1 to be
    chased, because X7's floor was 0 instead of -BCL."""
    t = SurveyTable(constants=C, rows=[_row(x1=-20, x7=0)])
    r = solve_depth(t)
    assert r.fits
    assert r.shift == 20.0
    assert r.touched == []


def test_depth_search_stops_at_push_budget():
    """X1 short by 60 but only 45mm of budget exists -> spend all 45, X1 still cut."""
    t = SurveyTable(constants=C, rows=[_row(x1=-60, x7=0)])
    r = solve_depth(t)
    assert r.shift == 45.0
    assert r.touched == [("X1", "A")]
    # and X7 must sit exactly on its floor, not below it
    after = apply_shift(t.base_deltas(), DEPTH_COLUMNS, DEPTH_DIRECTION, r.shift)
    assert after["X7"]["A"] == -45
    assert count_deficient(after, ("X7",), deficiency_floors(t, r.shift)) == 0


def test_forced_pull_when_push_negative():
    t = SurveyTable(constants=C, rows=[_row(x1=0, x7=-50)])
    r = solve_depth(t)
    assert r.fits and r.forced
    assert r.shift == -5.0                      # PUSH = 45 + (-50)
    assert r.touched == [("X1", "A"), ("X3", "A")]   # pull always costs X1/X3


def test_no_movement_when_nothing_is_deficient():
    t = SurveyTable(constants=C, rows=[_row()])
    r = solve_depth(t)
    assert r.shift == 0.0 and r.touched == []


# ------------------------------------------------- depth Case B (limit wall)

def test_limit_wall_uses_shift_units_not_raw_reading():
    """REGRESSION. limit_wall.value is a raw measured reading (~1145mm). The
    pre-fix code assigned it straight to `must` and compared it to `can`
    (~45mm), so Case B declared 'doesn't fit' on every realistic project."""
    row = _row(x1=-20, x7=0)
    t = SurveyTable(constants=C, rows=[row], depth_openings_cuttable=False,
                    limit_wall=LimitWall("A", ("X1",), row.measured["X1"]))
    r = solve_depth(t)
    assert r.fits, r.reason
    assert r.shift == 20.0


def test_limit_wall_beyond_budget_does_not_fit():
    row = _row(x1=-60, x7=0)
    t = SurveyTable(constants=C, rows=[row], depth_openings_cuttable=False,
                    limit_wall=LimitWall("A", ("X1",), row.measured["X1"]))
    r = solve_depth(t)
    assert not r.fits
    assert "60.0mm push" in r.reason and "45.0mm is available" in r.reason


def test_limit_wall_forces_shift_beyond_need():
    """must > need -> forced to exactly must, no search."""
    rows = [_row("A", x1=-30), _row("B", x1=-5)]
    t = SurveyTable(constants=C, rows=rows, depth_openings_cuttable=False,
                    limit_wall=LimitWall("A", ("X1",), rows[0].measured["X1"]))
    r = solve_depth(t)
    assert r.fits and r.shift == 30.0


def test_forced_pull_breaking_limit_wall_does_not_fit():
    rows = [_row("A", x1=-2, x7=-50)]
    t = SurveyTable(constants=C, rows=rows, depth_openings_cuttable=False,
                    limit_wall=LimitWall("A", ("X1",), rows[0].measured["X1"]))
    r = solve_depth(t)
    assert not r.fits and "Forced pull" in r.reason


# -------------------------------------------------------------- lateral solve

def _lateral(rows, depth_shift=0.0):
    t = SurveyTable(constants=C, rows=rows)
    floors = deficiency_floors(t, depth_shift)
    after = apply_shift(t.base_deltas(), DEPTH_COLUMNS, DEPTH_DIRECTION, depth_shift)
    return t, solve_lateral(t, after, floors, compute_zmin(C), compute_omin(C))


def test_lateral_precheck_x2_exceeds_omin():
    _, r = _lateral([_row(x2=-100)])          # Omin = 89
    assert not r.fits and "Omin" in r.reason


def test_lateral_precheck_x4_exceeds_zmin():
    _, r = _lateral([_row(x4=-5)])            # Zmin = 1
    assert not r.fits and "Zmin" in r.reason


def test_lateral_opposite_direction_conflict_postcheck():
    """Step 4. X2 needs Omega, X4 needs Z; each passes its own cap alone, but
    one shared shift cannot clear both. Only the post-check catches this."""
    _, r = _lateral([_row(x2=-1, x4=-1)])     # need_x2=1 <= 89, need_x4=1 <= 1
    assert not r.fits
    assert "opposite-direction" in r.reason
    assert set(c for c, _ in r.touched) <= {"X2", "X4"}


def test_lateral_cures_x2_and_x5_together():
    """Both want Omega. X5 only has to reach its -15 floor, not 0, so 15mm of
    shift clears it -- and that also covers X2's 10mm need.
    X4 needs slack: at exactly nominal, ANY Omega push breaks it."""
    _, r = _lateral([_row(x2=-10, x4=+50, x5=-30)])
    assert r.fits and r.shift == 15.0 and r.residual == []


def test_x5_within_allowance_is_not_moved_for():
    """delta -10 is above the not-recessed floor of -15 -> false positive."""
    _, r = _lateral([_row(x5=-10)])
    assert r.fits and r.shift == 0.0 and r.residual == []


def test_recess_widens_the_allowance():
    """delta -30 is genuine when not recessed, absorbed once recessed."""
    _, r_flat = _lateral([_row(x4=+50, x5=-30)], depth_shift=0.0)
    assert r_flat.shift == 15.0                                      # to the -15 floor
    _, r_rec = _lateral([_row(x4=+50, x5=-30)], depth_shift=21.0)    # FBIT 20 -> recessed
    assert r_rec.shift == 0.0 and r_rec.residual == []


def test_lateral_shift_may_not_push_a_passing_level_under_its_floor():
    """REGRESSION. X6 sits at -14, just inside the -15 floor, so the old code
    dropped it from the objective entirely and never noticed that curing X5
    pushed it to -19. The optimum must trade the two off, not ignore one."""
    t, r = _lateral([_row(x2=+50, x4=+50, x5=-30, x6=-14)])
    assert r.fits
    final = apply_shift(t.base_deltas(), LATERAL_COLUMNS,
                        {"X2": +1, "X4": -1, "X5": +1, "X6": -1}, r.shift)
    floors = deficiency_floors(t, 0.0)
    n_reported = sum(1 for c in ("X5", "X6") if final[c]["A"] < floors[c]["A"])
    assert n_reported == len(r.residual)      # nothing silently dropped


def test_lateral_ties_prefer_least_movement():
    _, r = _lateral([_row()])                 # nothing deficient, every s ties
    assert r.shift == 0.0


def test_residual_is_not_fatal():
    """X5 short by more than Omin allows -> still 'fits', reported as residual."""
    _, r = _lateral([_row(x5=-200)])
    assert r.fits and r.residual == [("X5", "A")]


# ------------------------------------------------------------- orchestration

def test_evaluate_end_to_end_demo():
    rep = evaluate(demo_table())
    assert rep.fits
    assert rep.depth.shift == -5.0            # forced pull, PUSH = 45 - 50
    assert rep.lateral.shift == 3.0           # small Omega push cures X5 @ level 3
    assert rep.lateral.residual == [("X5", "10"), ("X6", "10")]   # controller floor
    assert rep.final_deltas is not None


def test_depth_range_is_capped_by_x1_x3_need_only():
    """DOCUMENTS A METHODOLOGY LIMITATION, not a bug.

    Here X7 has 50mm of slack (PUSH = 95mm available) and X5 is 30mm short.
    Pushing back 21mm would recess the frame (FBIT=20), widen X5's allowance
    from -15 to -40, and cure it for free -- no lateral movement, no cutting.

    The method cannot reach that. Doc Part 2.3 caps the depth search at
    `need = |min(minX1, minX3)|`, which is 0 here, so the range collapses to
    [0, 0] and Part 5's tie-break has nothing to choose between. Depth is
    spent only to fix depth; it is never spent to buy lateral allowance.

    Change `hi` in solve_depth to `can` (instead of min(need, can)) to open
    this up -- but that is a methodology decision, so it is NOT made here."""
    rows = [_row("A", x7=+50, x4=+50, x5=-30)]
    t = SurveyTable(constants=C, rows=rows)
    rep = evaluate(t)
    assert rep.fits
    assert rep.depth.search_range == (0.0, 0.0)
    assert rep.depth.shift == 0.0             # recess never considered
    assert rep.lateral.shift == 15.0          # paid for laterally instead


def test_evaluate_reports_no_fit_from_lateral():
    t = SurveyTable(constants=C, rows=[_row(x2=-100)])
    rep = evaluate(t)
    assert not rep.fits and "lateral-axis" in rep.summary


def test_frange_rejects_empty_range():
    try:
        frange(5.0, 1.0)
    except ValueError:
        return
    raise AssertionError("frange should refuse an inverted range")


# --------------------------------------------------------------------- runner

if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items())
             if n.startswith("test_") and callable(f)]
    failures = []
    for name, fn in tests:
        try:
            fn()
            print(f"  PASS  {name}")
        except Exception as exc:
            import traceback
            failures.append((name, exc))
            tb = traceback.extract_tb(exc.__traceback__)[-1]
            print(f"  FAIL  {name}\n          line {tb.lineno}: {tb.line}\n"
                  f"          {type(exc).__name__}: {exc or '(no message)'}")
    print(f"\n{len(tests) - len(failures)}/{len(tests)} passed")
    if failures:
        raise SystemExit(1)
