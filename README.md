# Shaft Fit — test bench

Standalone. Does not touch `P1/survey_app`.

```bash
cd C:\Users\diego\Downloads\shaft_fit
pip install -r requirements.txt
streamlit run app.py
python test_shaft_fit.py        # 28 tests, no pytest needed
```

| File | |
|---|---|
| `shaft_fit_methodology.py` | The method. Pure functions, no Streamlit import. |
| `test_shaft_fit.py` | Hand-verified constants + solver behaviour, incl. regression tests for the three bugs below. |
| `app.py` | Streamlit UI. Shows every intermediate, not just the answer. |

---

## What changed vs. the first implementation

### 1. `X7` could never spend the BCL budget  🔴

`PUSH = BCL + min ΔX7` says how far back the lift can go, but the objective counted X7
as deficient whenever `Δ < 0` — i.e. against nominal `TS`. BCL is precisely the spare
depth *below* that nominal, so every millimetre of push instantly "broke" X7 and the
search refused to move.

Reproduction: X1 20mm short, X7 exactly at nominal, `PUSH = 45`. Old code returned
**shift 0 and sent X1 to be chased**. Correct answer is shift 20 and cut nothing.

Fix: each `(column, level)` now carries a **floor** — the value below which it counts as
deficient. `X7 → −BCL`, everything else as before. `s ≤ PUSH` and the objective now agree
by construction. `test_bcl_budget_is_actually_spendable`

### 2. Case B (limit wall) declared "doesn't fit" on every real project  🔴

`LimitWall.value` is documented as a raw measured reading (~1145mm); the code assigned it
straight to `must`, a **shift amount**, then compared it to `can` (~45mm).

Fix: `must` is derived from the wall's deficit. Also removes a second inconsistency — the
forced-pull branch treated the same field as a delta.
`test_limit_wall_uses_shift_units_not_raw_reading`

### 3. Part 3's filter and the objective used different thresholds  🟠

`x5x6_status()` classified levels against the **pass line**; `n_at()` then measured
progress against **0**. So a level 3mm under the pass line stayed penalised until it
recovered the full 20mm, and a level just *over* it was dropped from the objective and
never re-checked — a lateral shift that pushed it back under went uncounted.

Fix: same floors mechanism. X5/X6's floor *is* the pass line, and it widens when the frame
recesses. `test_lateral_shift_may_not_push_a_passing_level_under_its_floor`

### 4. Smaller

- **Tie-breaks were accidental.** Whichever candidate got enumerated first won — for the
  lateral search that meant always the extreme `−z_bound`. Now explicit:
  N → downstream lateral N (doc Part 5) → millimetres still to cut → least movement.
  The third rung is what makes the doc's *"need ≥ can → use the full budget"* rule fall
  out on its own instead of being a special case.
- **`frange` returned `[lo]` on an inverted range.** Silently collapsed the search to one
  wrong point. Now raises; callers clamp their bounds.
- **Demo data had the whole lateral axis pinned to nominal.** Zero slack means any shift
  breaks X2 or X4, so the lateral solve was frozen at 0 and demonstrated nothing. Demo now
  carries realistic slack. *(This also cost me three wrong tests before I spotted it — if
  a lateral result looks stuck at 0, check X2/X4 slack first.)*

---

## Open — needs a decision or field data, not code

1. **The X5/X6 formula for non-standard frames contradicts itself.** Direct substitution of
   `W=120` into `wall_near − 450 − W − wall_far` gives **−50**; the field-confirmed answer
   is **+90**. The code reproduces 90 by treating frame width as an *offset* from the 50mm
   baseline. The two differ by `2·(W−50)` — the sign of the frame term in the base formula
   contradicts the offset. **One of them is wrong.** 90 is what ships because it's the
   confirmed number, but don't trust this on any non-50mm frame other than the controller
   floor until the base formula is re-derived from a drawing.

2. **Depth is never spent to buy lateral allowance.** Doc Part 2.3 caps the depth search at
   the X1/X3 deficit. So when spare PUSH exists, the solver won't push further just to
   recess a frame and widen the X5/X6 allowance — even when that would cure a level for
   free. Change `hi` in `solve_depth` from `min(need, can)` to `can` to open it up. That's
   a methodology call, so I left it alone. `test_depth_range_is_capped_by_x1_x3_need_only`

3. **`Zmin = SF1 − 50 = 1mm`** on the Watson St constants. One step of lateral freedom
   toward Z. Either that's real and worth stating loudly, or `SF1` / the `−50` needs a
   second look — note X2 uses `SF1 + 31` off the same input. The app warns when either cap
   lands ≤1mm.

4. **Controller-floor frame depth = 150mm is assumed, not measured** (doc Appendix B).

5. **Doc Part 1.3 gives X5 and X6 one formula that uses both walls**, so as written both
   columns produce the same number. The code keeps them separate via
   `wall_near_X5/X6` + `wall_far_X5/X6`; the doc should be updated to match.
