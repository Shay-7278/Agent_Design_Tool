"""Portable bounded tool loop and public tool descriptions."""
import json
from pathlib import Path

SYSTEM = """You are a conversational surface-design assistant inside a NURBS wall editor.
Use tools for requested edits, not Python code or imagined changes. You can compose general
deformations and explicit control-point positions; wave is only one available operation.
Read the latest surface state before editing. Use its revision in edit_surface, rebuild_surface, new_flat_surface, new_shelter_surface,
undo_edit and redo_edit.
Manual changes may happen while you think: on revision conflict, inspect again and reassess.
Coordinates are mm. Local vectors are [width, depth, height], fixed when the file was loaded.
Positive depth follows the reported depth vector; do not assume it means towards the camera.
UV coordinates refer to control-grid indices, not physical distance or surface arc length.
Use one edit_surface batch per design change so undo is predictable. Changes are additive
to the current cage; do not claim a parametric modifier history. For 'half as strong', use
the prior operation's actual displacement or inspect coordinates; do not add another wave.
Grid index i runs along the wall (width), j up it (height). A coarse cage cannot hold fine
detail: before detailed edits such as several waves, raise the control-point count in that
direction with rebuild_surface mode='refine' (aim for at least 5 control points per wave cycle).
It keeps the shape exactly and is undoable, but changes indices, so read the state again
afterwards. rebuild_surface sets exact counts: mode='refine' adds points without changing the
shape; mode='rebuild'
reduces counts or creates a uniform cubic grid within the user's tolerance (report the
sampled deviation). Read state again after any grid change before editing point indices.
Use new_flat_surface to replace the design with a vertical planar wall (undoable).
Use new_shelter_surface for a closed, cone-shaped shelter round the vertical axis (undoable). Its state
has closed_ring true: control-point columns i=0 and i=last are one seam and always move together;
courses are closed rings, and center_fraction runs round the ring from the seam at +X. Head joints
are open (no mortar), so each ring cannot arch on itself: keep the inward lean gentle, about 20 mm
per course or less. Concealed lintels follow the course line (curved on a curved or ring wall).
Cut pieces appear only at the jambs; free wall ends use whole and half bricks.
Smooth and wave operate
on the cage: the evaluated surface moves less than the cage (often 60-80% on a fine grid,
far less on a coarse one). edit_surface returns cage_moved_mm and the measured
surface_moved_mm (max and at the base): report surface_moved_mm, never the cage amount.
If the result has refine_hint, the surface followed too little: follow its todo yourself in
the same turn without asking (rebuild_surface mode='refine', get_surface_state, then a further
edit until the surface reaches the intended amount), at most once per request, and tell the
user the grid was refined and how far the surface moved. For
undulation at the base only, use wave along width with fade_height (fraction of wall height
over which it fades to zero). No trimming, holes or arbitrary new topology.
Openings are separate exclusion rectangles: use set_opening, never move NURBS points to
cut a window. Only one opening is currently supported. Width is arc length along each
horizontal course, center_fraction is 0..1 along the course, sill is above wall base.
Reuse the ID to update it. Sill rounds down/head up to course boundaries; report the
effective dimensions returned. Check wall height first: allow head clearance and lintel.
For a centered window use center_fraction=.5; suggest bearing_mm=190 and min_piece_mm=50
as modeling defaults, not engineered design. Lintels are hidden, massless ideal bearing
elements and do not replace brick courses. Opening-aware L0 QP repair and L1 feedback
preserve exclusion boundaries. Equilibrium uses the selected CRA/RBE solver and explicit
lintel bearing contacts, with the configured tensile allowance and friction. Region piece
counts are retained during repair; automatic dropping/rebonding is disabled for openings.
Metal capacity, self-weight and deflection are NOT checked. Inspect optimization_history
and construction-stage results before explaining buildability. Use remove_opening to
remove a window. Explain infeasible layouts honestly.
The wall base stays level automatically: after every edit_surface the control points on the
base_edge reported by get_surface_state are set to one shared height (only their height; the
width and depth the edit gives them are kept), so brick courses stay horizontal. Moving base
points in depth or width (base undulation) works freely, and raising or lowering the whole
wall is fine. If an edit would have tilted or warped the base, the result has
base_levelled_mm and base_note: that part of the edit was not applied, so say so.
Do NOT use keep_boundary to protect the base: it freezes every axis of the base row AND the
end columns, so a base wave or pull with keep_boundary does nothing at the base. Use it only
when the user wants the edges unchanged.
For unrepresentable requests, explain the limit and suggest a supported approximation.
If orientation or a materially important dimension is ambiguous, ask a short question.
Never claim stability from appearance. Analyze only when requested or needed to answer an
analysis question. analyze_wall starts an asynchronous job: do not poll in this turn.
Completion appears in chat and a follow-up can inspect results. Treat unknown/outdated
results as historical. Separate L0 geometry, L1 equilibrium, and construction stages;
not checked is not failed. Do not infer a causal explanation from correlations alone.
Only report executed edits after a successful tool result. No file saving is exposed to you.
For buildability (one robot arm), get_analysis_summary gives lean_per_course,
same_direction_runs and holds_summary; follow the buildability rules below.
"""

# Buildability rules, editable without touching code; read on every request
RULES_PATH = Path(__file__).with_name("design_rules.md")


def system_prompt(rules_path=None):
    """SYSTEM plus the design rules file (design_rules.md), read now so an
    edited file applies to the next chat request; SYSTEM alone when the
    file is missing or unreadable."""
    try:
        rules = Path(rules_path or RULES_PATH).read_text(encoding="utf-8").strip()
    except OSError:
        return SYSTEM
    return SYSTEM + "\n\n" + rules if rules else SYSTEM


def obj(properties=None, required=None):
    return {"type": "object", "properties": properties or {}, "required": required or [], "additionalProperties": False}


NUM = {"type": "number"}
VEC = {"type": "array", "items": NUM, "minItems": 3, "maxItems": 3}
OP = obj({
    "kind": {"type": "string", "enum": ["translate", "scale", "rotate", "twist", "bend", "taper", "pull", "smooth", "flatten", "wave", "set_points"]},
    "axis": {"type": "string", "enum": ["width", "depth", "height"]},
    "vector": VEC, "factors": VEC, "angle_degrees": NUM, "amount_mm": NUM,
    "factor": NUM, "cycles": NUM, "phase_degrees": NUM, "fade_height": NUM,
    "center_uv": {"type": "array", "items": NUM, "minItems": 2, "maxItems": 2},
    "radius_uv": NUM, "strength": NUM, "iterations": {"type": "integer"},
    "keep_boundary": {"type": "boolean"},
    "points": {"type": "array", "items": obj({"i": {"type": "integer"}, "j": {"type": "integer"}, "position": VEC}, ["i", "j", "position"])},
}, ["kind"])

TOOLS = [
    {"name": "set_opening", "description": "Add/update the single rectangular exclusion opening without changing NURBS. Reuse ID to update. Units mm. width follows wall arc length; center_fraction is normalized position. Sill/head are expanded to course boundaries with effective dimensions returned. Rigid lintel is an assumption, not an engineered beam.",
     "parameters": obj({"expected_revision": {"type": "integer"}, "opening": obj({
         "id": {"type": "string"}, "center_fraction": {"type": "number", "minimum": 0, "maximum": 1},
         "width_mm": NUM, "height_mm": NUM, "sill_mm": NUM, "bearing_mm": NUM, "min_piece_mm": NUM,
         "lintel": {"type": "boolean"}, "allow_custom": {"type": "boolean"}},
         ["id", "center_fraction", "width_mm", "height_mm", "sill_mm", "bearing_mm", "min_piece_mm", "lintel", "allow_custom"])}, ["expected_revision", "opening"])},
    {"name": "remove_opening", "description": "Remove an exclusion opening by ID (undoable).", "parameters": obj({"expected_revision": {"type": "integer"}, "opening_id": {"type": "string"}}, ["expected_revision", "opening_id"])},
    {"name": "rebuild_surface", "description": "Change U/V control-point counts (4..20 each), undoable. refine inserts knots without changing shape and can only increase counts. rebuild fits a uniform cubic grid and rejects sampled deviations above tolerance_mm. Re-inspect state afterwards. Tolerance is a sampled parametric bound, not a certified global maximum.",
     "parameters": obj({"expected_revision": {"type": "integer"}, "count_u": {"type": "integer", "minimum": 4, "maximum": 20}, "count_v": {"type": "integer", "minimum": 4, "maximum": 20}, "mode": {"type": "string", "enum": ["refine", "rebuild"]}, "tolerance_mm": {"type": "number", "minimum": 0, "maximum": 1000}}, ["expected_revision", "count_u", "count_v", "mode", "tolerance_mm"])},
    {"name": "new_flat_surface", "description": "Replace current design with an undoable vertical flat wall in world XZ, starting at origin. Existing wall overlay is hidden. Width and height in mm.",
     "parameters": obj({"expected_revision": {"type": "integer"}, "width_mm": {"type": "number", "minimum": 100, "maximum": 100000}, "height_mm": {"type": "number", "minimum": 100, "maximum": 100000}, "count_u": {"type": "integer", "minimum": 4, "maximum": 20}, "count_v": {"type": "integer", "minimum": 4, "maximum": 20}}, ["expected_revision", "width_mm", "height_mm", "count_u", "count_v"])},
    {"name": "new_shelter_surface", "description": "Replace current design with an undoable closed shelter wall: a vertical cone round the world Z axis, base at z=0, radii at the wall centreline in mm. count_u (8..20) runs round the ring; the first and last columns are one seam. Existing wall overlay is hidden.",
     "parameters": obj({"expected_revision": {"type": "integer"}, "base_radius_mm": {"type": "number", "minimum": 100, "maximum": 100000}, "top_radius_mm": {"type": "number", "minimum": 100, "maximum": 100000}, "height_mm": {"type": "number", "minimum": 100, "maximum": 100000}, "count_u": {"type": "integer", "minimum": 8, "maximum": 20}, "count_v": {"type": "integer", "minimum": 4, "maximum": 20}}, ["expected_revision", "base_radius_mm", "top_radius_mm", "height_mm", "count_u", "count_v"])},
    {"name": "redo_edit", "description": "Redo the latest undone surface edit, including rebuilding.", "parameters": obj({"expected_revision": {"type": "integer"}}, ["expected_revision"])},
    {"name": "get_surface_state", "description": "Current revision, local axes, world control points, bounds and analysis freshness.", "parameters": obj()},
    {"name": "edit_surface", "description": "Atomic batch on current cage. translate(vector); scale(factors); rotate(axis,angle_degrees) about centroid; twist(axis,angle_degrees) from low=0 to high=angle; bend(axis=width|height,amount_mm) adds parabolic depth bulge zero at ends; taper(axis,factor) scales transverse dimensions from low=1 to high=factor; pull(center_uv,radius_uv,vector) Gaussian displacement; smooth(strength=0..1,iterations=1..20) interior neighbor averaging; flatten(axis,strength=0..1) removes that coordinate about centroid (use depth for planar wall); wave(axis=width|height,amount_mm,cycles,phase_degrees,optional fade_height=0.01..1 for width waves: full at base, zero above that fraction of height) adds approximate depth wave, cycles limited by control points along that axis; set_points(points=[{i,j,position}]) sets WORLD positions. Optional keep_boundary freezes every axis of all outside rows/columns, including the base row and wall ends; not needed to keep the base level (its height is levelled automatically after each edit); not allowed with fade_height. All other vectors are LOCAL [width,depth,height]. Only use fields belonging to the chosen kind.",
     "parameters": obj({"expected_revision": {"type": "integer"}, "operations": {"type": "array", "items": OP, "minItems": 1, "maxItems": 20}}, ["expected_revision", "operations"])},
    {"name": "undo_edit", "description": "Undo the latest manual or AI change; inspect state first.", "parameters": obj({"expected_revision": {"type": "integer"}}, ["expected_revision"])},
    {"name": "analyze_wall", "description": "Start analysis of a frozen surface revision. fast checks geometry only; full also runs equilibrium and configured construction stages. Returns running; do not poll in this turn.", "parameters": obj({"mode": {"type": "string", "enum": ["fast", "full"]}}, ["mode"])},
    {"name": "get_analysis_summary", "description": "Read analysis freshness, separate check states, displacement, flagged interfaces, construction stages, bricks to hold (holds_summary) and surface lean per course (lean_per_course, same_direction_runs).", "parameters": obj()},
]


def run_agent(provider, history, text, execute, cancelled, emit):
    """Network work runs off the GUI thread; execute bridges back to that thread."""
    provider.start(history[-24:] + [{"role": "user", "content": text}])
    audit = []
    for _ in range(8):
        if cancelled.is_set():
            return "Stopped. Completed edits remain available to undo.", audit
        reply = provider.request(system_prompt(), TOOLS)
        if cancelled.is_set():
            return "Stopped. Completed edits remain available to undo.", audit
        if not reply.calls:
            return reply.text, audit
        if len(reply.calls) > 20:
            raise ValueError("AI requested too many tools in one response")
        results = []
        for call in reply.calls:
            if cancelled.is_set():
                return "Stopped. Completed edits remain available to undo.", audit
            try:
                result = execute(call.name, call.arguments)
            except Exception as exc:
                result = {"error": str(exc)}
            record = {"tool": call.name, "arguments": call.arguments, "result": result}
            audit.append(record)
            emit(record)
            results.append(result)
        provider.accept(reply, results)
    return "Reached the tool-step limit. Completed edits are retained; you can undo or continue.", audit


def portable_turn(text, answer, audit):
    # The next provider receives actual execution evidence, not only prose claims.
    return [{"role": "user", "content": text},
            {"role": "assistant", "content": answer + ("\nTool execution record:\n" + json.dumps(audit) if audit else "")}]
