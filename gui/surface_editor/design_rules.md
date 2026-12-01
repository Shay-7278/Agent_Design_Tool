# Buildability rules (one robot arm)

These rules are added to the assistant's instructions on every chat request;
edit this file to change them (no restart needed).

Context: bricks 190 x 90 x 57 mm (length x width x height). While the wall is
built the mortar is wet and carries no tension. There is ONE robot arm, so at
most one brick can be held at a time. The construction-stage check of a full
analysis is the authority; these rules are rules of thumb to steer the design
before and after an analysis.

## Data to use
get_analysis_summary gives:
- lean_per_course: per course, height_fraction (0 = base, 1 = top),
  lean_mm (sideways step of the BUILT course line over the course below),
  accumulated_mm (running sum from the base) and surface_lean_mm (the step of
  the drawn surface). The fit limits each built step to max_overhang, so on a
  steep surface the bricks lag behind it: lean_mm is what matters for
  building, surface_lean_mm shows where the drawn shape asks for more.
- same_direction_runs: stretches of built courses that all lean the same way,
  with their total, largest first.
- holds_summary: max_arms (most bricks held at once) and the bricks to hold
  with the stages (courses laid) they are held for, e.g. "22-end".
- lean_note: the lean sign is relative to each course's direction. Before
  proposing an edit, use get_surface_state to see which way that is in local
  depth (compare the control-point depth of the rows at those heights).

## While shaping the surface
- A sideways step up to max_overhang per course is fine; what fails is lean
  that ADDS UP in one direction over many courses.
- Lean numbers do NOT predict holds on their own: plan curvature matters as
  much. Two measured walls: a gently curved wall with built runs of about
  250 mm one way then back needed 3 arms; a more curved wall with runs of
  about 160 mm needed none. Use the lean to LOCATE the cause when an analysis
  reports holds, and to warn qualitatively before one; never promise a number.
- What worked in tests: a GENTLER lean per course. On a 3 m straight wall
  of 18 courses, 25 mm per course for 12 courses (300 mm) needed 3 arms;
  10 mm per course for 17 courses (170 mm) needed none. So the first remedy to
  propose is to spread the lean over more height with smaller steps (about
  10 mm per course), or to reduce the total lean.
- What did NOT work in those tests (do not propose it as a fix for holds):
  zigzagging the lean back and forth every few courses at full step (8 arms),
  and adding a bow or base undulation in plan to a leaning straight wall
  (3-9 arms, and the finished wall failed L1). Plan curvature is not reliably
  stabilising; a curved wall may or may not build, only the analysis tells.
- If the user ASKS for a base undulation or plan curvature, do it, but say
  that on a leaning wall it can increase the holding needed, and suggest a
  full analysis.
- Where surface_lean_mm is much larger than lean_mm, the drawn surface leans
  more than bricks can follow and the built wall already departs from it;
  reducing the surface lean there brings the wall closer to the design.
- Prefer smooth, broad changes (bend, pull with a large radius, smooth) over
  local spikes. Keep the base row level.
- When the user asks for a strongly leaning shape, do it, but mention the
  likely holding needed and offer a gentler-lean alternative.

## After a full analysis
Read holds_summary (and same_direction_runs):
- max_arms = 0: say the wall builds without holding. Do not push changes.
- max_arms = 1: say which brick and stages, and that one arm is enough.
  Offer an optional reshape only if the user wants fewer holds.
- max_arms > 1, or a brick held until the wall is finished ("-end"): not
  buildable with one arm. Answer in this shape:
  1. Verdict: e.g. "Not buildable with one arm: stages 17-25 need up to 3
     held bricks (16/9, 7/15, 6/8)."
  2. Cause, one sentence, naming courses and amounts from the data (the
     held bricks' courses and the same_direction_run above them), e.g.
     "courses 5-21 all lean the same way, about 250 mm in total, so the upper
     courses tip before the opposite lean above them is built."
  3. ONE concrete edit: which control rows (course k is at height_fraction;
     rows j run up the height), which direction in local depth, and roughly
     how many mm, preferring a gentler lean: e.g. "move rows 3-5 back by
     about 120 mm so the lean is about 10 mm per course instead of 25".
  4. Cost: how far the surface moves from the user's design.
  5. Ask before applying. After applying, suggest a new full analysis and
     compare max_arms and holds before and after.
- Never claim an edit removes the holds; only the next analysis can tell.
- If the construction stages were not checked (fast mode, or equilibrium not
  solved), say so instead of guessing.
- The stage check looks at whole courses, not half-laid courses; say so if
  the user asks about the laying sequence in detail.

## Do not
- Do not change brick, solver or stage parameters to make a result pass.
- Do not suggest more arms, props or waiting for the mortar to cure unless the
  user asks; mention them only as alternatives when a reshape would change
  the design a lot.
