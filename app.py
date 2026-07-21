"""
Shaft Fit & Lift Placement -- Streamlit test bench.

Purpose: let you drive the methodology by hand against real or invented survey
data and SEE why it decided what it decided. Every intermediate the document
talks about (BCL, PUSH, Zmin, Omin, FBIT per level, the pass line per level,
the N(s) curve for both axes) is on screen, not just the final answer.

Run:  streamlit run app.py
"""

import pandas as pd
import streamlit as st

from shaft_fit_methodology import (
    ALL_COLUMNS, DEPTH_COLUMNS, LATERAL_COLUMNS, DEPTH_DIRECTION, LATERAL_DIRECTION,
    STEP, NONSTANDARD_FRAME_NOTE,
    DrawingConstants, FrameProfile, LevelSurveyRow, LimitWall, SurveyTable,
    STANDARD_FRAME, CONTROLLER_FRAME, WATSON_ST_CONSTANTS, demo_table,
    compute_bcl, compute_zmin, compute_omin, compute_fbit, is_recessed,
    pass_line, deficiency_floors, apply_shift, count_deficient, worst, frange,
    solve_lateral, evaluate,
)

st.set_page_config(page_title="Shaft Fit — Test Bench", layout="wide")

FRAMES = {"Standard (50)": STANDARD_FRAME, "Controller (120)": CONTROLLER_FRAME}


# ------------------------------------------------------------------ sidebar

st.sidebar.header("Drawing constants")
d = WATSON_ST_CONSTANTS


def num(label, value, help=None):
    return st.sidebar.number_input(label, value=float(value), step=1.0, help=help)


c1, c2 = st.sidebar.columns(2)
with c1:
    TS = st.number_input("TS — shaft depth", value=float(d.TS), step=1.0)
    TSW = st.number_input("TSW — wall→sill edge", value=float(d.TSW), step=1.0,
                          help="Front wall to INTERNAL edge of landing sill. Not TKSW.")
    SF1 = st.number_input("SF1 — Z side", value=float(d.SF1), step=1.0)
    SG = st.number_input("SG — cwt centre", value=float(d.SG), step=1.0)
with c2:
    TKSW = st.number_input("TKSW — wall→guide CL", value=float(d.TKSW), step=1.0)
    TK2 = st.number_input("TK2 — car depth", value=float(d.TK2), step=1.0)
    SF2 = st.number_input("SF2 — Omega side", value=float(d.SF2), step=1.0)
    TG = st.number_input("TG — cwt width", value=float(d.TG), step=1.0)

st.sidebar.caption("Door-opening walls (X5 / X6)")
w1, w2 = st.sidebar.columns(2)
with w1:
    wn5 = st.number_input("wall_near X5", value=float(d.wall_near_X5), step=1.0)
    wn6 = st.number_input("wall_near X6", value=float(d.wall_near_X6), step=1.0)
with w2:
    wf5 = st.number_input("wall_far X5", value=float(d.wall_far_X5), step=1.0)
    wf6 = st.number_input("wall_far X6", value=float(d.wall_far_X6), step=1.0)

constants = DrawingConstants(TS=TS, TKSW=TKSW, TSW=TSW, TK2=TK2, SF1=SF1, SF2=SF2,
                             SG=SG, TG=TG, wall_near_X5=wn5, wall_far_X5=wf5,
                             wall_near_X6=wn6, wall_far_X6=wf6)

st.sidebar.divider()
st.sidebar.header("Depth openings")
cuttable = st.sidebar.radio(
    "Can the door openings be cut?", [True, False],
    format_func=lambda b: "Case A — yes, cuttable" if b else "Case B — no, limit wall",
    help="Doc Part 2.3 / 2.4.")

limit_wall = None
if not cuttable:
    lw_level = st.sidebar.text_input("Limit wall — level", value="3")
    lw_cols = st.sidebar.multiselect("Limit wall — column(s)", ["X1", "X3"], default=["X1"])
    lw_val = st.sidebar.number_input("Limit wall — measured reading (mm)",
                                     value=float(TKSW - 150), step=1.0,
                                     help="RAW survey reading at that level. The required "
                                          "shift is derived from it.")
    if lw_cols:
        limit_wall = LimitWall(level=lw_level, columns=tuple(lw_cols), value=lw_val)


# ------------------------------------------------------- survey table editor

st.title("Shaft Fit & Lift Placement")
st.caption("Schindler F3 · reference implementation test bench")

if "survey" not in st.session_state:
    demo = demo_table()
    st.session_state.survey = pd.DataFrame([
        {"Level": r.level, **{c: r.measured[c] for c in ALL_COLUMNS},
         "Frame": "Controller (120)" if r.frame_profile is CONTROLLER_FRAME else "Standard (50)",
         "Sill": r.sill}
        for r in demo.rows
    ])

st.subheader("Survey — raw measured values")
st.caption("One row per level. Edit freely; add or delete rows with the table controls.")

edited = st.data_editor(
    st.session_state.survey, num_rows="dynamic", use_container_width=True,
    column_config={
        "Level": st.column_config.TextColumn(width="small"),
        "Frame": st.column_config.SelectboxColumn(options=list(FRAMES), width="medium"),
        "Sill": st.column_config.NumberColumn(help="Installer field input, feeds FBIT."),
        **{c: st.column_config.NumberColumn(format="%.1f") for c in ALL_COLUMNS},
    },
    key="editor",
)

col_a, col_b = st.columns([1, 5])
if col_a.button("Reset to demo"):
    del st.session_state.survey
    st.rerun()

rows = []
for _, r in edited.iterrows():
    if not str(r["Level"]).strip():
        continue
    try:
        rows.append(LevelSurveyRow(
            level=str(r["Level"]),
            measured={c: float(r[c]) for c in ALL_COLUMNS},
            frame_profile=FRAMES.get(r["Frame"], STANDARD_FRAME),
            sill=float(r["Sill"]),
        ))
    except (TypeError, ValueError):
        st.error(f"Level {r['Level']}: non-numeric or blank cell — fix it to continue.")
        st.stop()

if not rows:
    st.warning("No levels entered.")
    st.stop()

table = SurveyTable(constants=constants, rows=rows,
                    depth_openings_cuttable=cuttable, limit_wall=limit_wall)

if limit_wall and limit_wall.level not in [r.level for r in rows]:
    st.error(f"Limit wall references level '{limit_wall.level}', which is not in the survey.")
    st.stop()


# ------------------------------------------------------------- derived values

bcl, zmin, omin = compute_bcl(constants), compute_zmin(constants), compute_omin(constants)
base = table.base_deltas()
_, min_x7 = worst(base["X7"])
push = bcl + min_x7

st.subheader("Derived")
m = st.columns(5)
m[0].metric("BCL", f"{bcl:.1f}", help="(TS − TKSW − TK2) − 25. Spare depth below X7 nominal.")
m[1].metric("PUSH", f"{push:+.1f}", help="BCL + min ΔX7. Negative ⇒ forced pull.")
m[2].metric("Zmin", f"{zmin:.1f}", help="SF1 − 50. Cap on movement toward Z (limits X4).")
m[3].metric("Omin", f"{omin:.1f}", help="(SG − TG/2) − 25. Cap toward Omega (limits X2).")
m[4].metric("Required X1/X3", f"{table.required('X1'):.1f}")

if zmin <= 1 or omin <= 1:
    st.warning(f"Zmin={zmin:.1f} / Omin={omin:.1f} — a cap of ~1mm leaves essentially no "
               f"lateral freedom in that direction. Worth confirming SF1/SF2/SG/TG before "
               f"trusting a lateral result.")


# -------------------------------------------------------------------- solve

report = evaluate(table)
floors = report.floors or deficiency_floors(table, report.depth.shift)

st.subheader("Result")
if report.fits:
    st.success(report.summary.splitlines()[0])
else:
    st.error(report.summary.splitlines()[0])

r1, r2 = st.columns(2)
with r1:
    st.markdown("**Depth axis** (X1, X3, X7)")
    if report.depth.shift is not None:
        st.metric("Depth shift", f"{report.depth.shift:+.1f} mm",
                  help="Positive = pushed toward the back of the shaft.")
    st.caption(report.depth.reason)
with r2:
    st.markdown("**Lateral axis** (X2, X4, X5, X6)")
    if report.lateral and report.lateral.shift is not None:
        st.metric("Lateral shift", f"{report.lateral.shift:+.1f} mm",
                  help="Positive = toward Omega, negative = toward Z.")
    st.caption(report.lateral.reason if report.lateral else "not reached")

if report.depth.touched:
    st.warning("**Depth openings to cut:** " +
               ", ".join(f"{c} @ {lv}" for c, lv in report.depth.touched))
if report.lateral and report.lateral.touched:
    st.error("**Hard failures (non-cuttable hardware):** " +
             ", ".join(f"{c} @ {lv}" for c, lv in report.lateral.touched))
if report.lateral and report.lateral.residual:
    st.info("**Residual X5/X6 work** (non-fatal, Part 4.3 Step 5): " +
            ", ".join(f"{c} @ {lv}" for c, lv in report.lateral.residual))


# ------------------------------------------------------------ delta tables

def delta_frame(deltas, floors):
    return pd.DataFrame(
        [{"Level": lv, **{c: deltas[c][lv] for c in ALL_COLUMNS}} for lv in
         [r.level for r in rows]]).set_index("Level")


def style_deltas(df, floors):
    worst_cells = {}
    for c in ALL_COLUMNS:
        col = df[c]
        worst_cells[c] = col.idxmin() if len(col) else None

    def fmt(val, lv, c):
        floor = floors[c][lv]
        if val < floor:
            base_style = "background-color:#7f1d1d;color:#fff;"
        elif val < 0:
            base_style = "background-color:#78350f;color:#fff;"   # under nominal, inside allowance
        else:
            base_style = ""
        if worst_cells[c] == lv:
            base_style += "border:2px solid #f59e0b;"
        return base_style

    return df.style.apply(
        lambda col: [fmt(v, lv, col.name) for lv, v in col.items()], axis=0
    ).format("{:+.1f}")


st.subheader("Deltas (measured − required)")
st.caption("🟥 below its floor → genuine deficiency · 🟧 below nominal but inside the "
           "Part 3.3 allowance → false positive · 🟨 border = worst in column")

t1, t2 = st.tabs(["Before shift", "After shift"])
with t1:
    st.dataframe(style_deltas(delta_frame(report.base_deltas, floors), floors),
                 use_container_width=True)
with t2:
    if report.final_deltas:
        st.dataframe(style_deltas(delta_frame(report.final_deltas, floors), floors),
                     use_container_width=True)
    else:
        st.caption("No shift applied — solve did not complete.")

with st.expander("Floors per cell (the line each value must clear)"):
    st.caption("X1/X3/X2/X4 → 0 · X7 → −BCL (spare depth is spendable) · "
               "X5/X6 → Part 3.3 pass line, which widens when the frame is recessed.")
    st.dataframe(delta_frame(floors, floors).style.format("{:+.1f}"),
                 use_container_width=True)


# --------------------------------------------------------- per-level FBIT

st.subheader("FBIT & recess, per level")
shift = report.depth.shift if report.depth.shift is not None else 0.0
fb = []
for r in rows:
    fbit = compute_fbit(r, constants.TSW)
    rec = is_recessed(shift, fbit)
    req5 = table.required("X5", r.frame_profile)
    fb.append({
        "Level": r.level, "Frame": r.frame_profile.name,
        "Sill": r.sill, "Frame depth": r.frame_profile.depth,
        "FBIT": fbit, "Needs shift ≥": fbit + 1,
        "Recessed?": "yes" if rec else "no",
        "Required X5/X6": req5,
        "Pass line": pass_line(req5, r.frame_profile.width, rec),
    })
st.dataframe(pd.DataFrame(fb).set_index("Level"), use_container_width=True)


# ------------------------------------------------------------- N(s) curves

st.subheader("Objective curves — N(s)")
st.caption("The count of (column, level) pairs still below their floor at each candidate "
           "shift. The solver picks the minimum; ties break on millimetres-to-cut, then "
           "on least movement.")

g1, g2 = st.columns(2)

with g1:
    st.markdown("**Depth**")
    lo, hi = report.depth.search_range or (0.0, 0.0)
    if report.depth.shift is None:
        st.info("Depth axis rejected before any search ran — see the reason above.")
    elif hi > lo:
        depth_curve = pd.DataFrame({
            "shift": frange(lo, hi),
        })
        depth_curve["N"] = [
            count_deficient(apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, s),
                            DEPTH_COLUMNS, floors) for s in depth_curve["shift"]]
        st.line_chart(depth_curve.set_index("shift"), height=220)
    else:
        st.info(f"Search range collapsed to a single point ({lo:.1f}mm) — "
                f"{'forced shift, no search' if report.depth.forced else 'no depth deficiency to solve'}.")

with g2:
    st.markdown("**Lateral**")
    if report.lateral and report.lateral.search_range:
        zlo, ohi = report.lateral.search_range
        after_depth = apply_shift(base, DEPTH_COLUMNS, DEPTH_DIRECTION, shift)
        if ohi > zlo:
            lat_curve = pd.DataFrame({"shift": frange(zlo, ohi)})
            lat_curve["N"] = [
                count_deficient(apply_shift(after_depth, LATERAL_COLUMNS, LATERAL_DIRECTION, s),
                                LATERAL_COLUMNS, floors) for s in lat_curve["shift"]]
            st.line_chart(lat_curve.set_index("shift"), height=220)
        else:
            st.info(f"Search range collapsed to a single point ({zlo:.1f}mm).")
    else:
        st.info("Lateral solve not reached (depth axis failed).")


# ------------------------------------------------------------------- notes

with st.expander("Known limitations of this implementation"):
    st.markdown(f"""
- **Non-standard frame widths.** {NONSTANDARD_FRAME_NOTE}
- **Depth is never spent to buy lateral allowance.** The depth search range is capped at
  the X1/X3 deficit (doc Part 2.3), so even when spare PUSH exists, the solver will not
  push further just to recess a frame and widen the X5/X6 allowance — the lift pays for
  that laterally instead. Opening this up is a methodology decision, not a code fix.
- **Controller-floor frame depth is assumed 150mm** — not measured in the field
  (doc Appendix B item 2).
- **No outlier detection.** One bad survey reading dictates the whole result
  (doc Appendix A).
- **No rotation/skew.** Rigid-body translation only.
- **Zmin/Omin orientation** assumes the Z bracket is on the SF1 side.
""")
