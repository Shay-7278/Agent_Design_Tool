"""Document revisions, tool dispatch and analysis provenance (no Qt dependency)."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import uuid
import copy

import numpy as np
import rhino3dm

from .model import NurbsModel
from .operations import apply_operations, local_frame
from . import refit, wall_view
from .topology import change_grid, plane, cone, closed_u, weld_u
from .openings import geometry, validate_openings

BASE_LEVEL_TOL = 0.5  # mm
EDGES = {"j=0": (slice(None), 0), "j=last": (slice(None), -1), "i=0": (0, slice(None)), "i=last": (-1, slice(None))}


MAX_GRID = 20        # rebuild_surface limit per direction
FOLLOW_MIN = 0.5     # the surface should move at least this share of the cage move ...
CAGE_MIN = 2.0       # ... once the cage moves more than this [mm]; else refine_hint
RESPONSE_RES = 30    # evaluation grid for measuring the surface move


def surface_response(cps_before, cps_after, model_before, model_after, base_edge):
    """How far an edit really moved the surface, for the agent: the control
    cage moves more than the evaluated surface, far more on a coarse grid.

    Returns {cage_moved_mm, surface_moved_mm {max, base}, follow (surface /
    cage)} and, when the surface followed less than FOLLOW_MIN of a cage move
    above CAGE_MIN, refine_hint: the current counts, suggested counts (up to
    MAX_GRID) and what to do (refine, re-read the state, top up the edit)."""
    cage = float(np.abs(np.asarray(cps_after) - np.asarray(cps_before)).max())
    a = model_before.evaluate(RESPONSE_RES, RESPONSE_RES)
    b = model_after.evaluate(RESPONSE_RES, RESPONSE_RES)
    d = np.linalg.norm(b - a, axis=-1)
    surf = float(d.max())
    base = float(d[EDGES[base_edge]].max())
    follow = surf / cage if cage > 1e-9 else 1.0
    out = {"cage_moved_mm": round(cage, 1),
           "surface_moved_mm": {"max": round(surf, 1), "base": round(base, 1)},
           "follow": round(follow, 2)}
    if cage > CAGE_MIN and follow < FOLLOW_MIN:
        n, m = np.asarray(cps_before).shape[:2]
        want = (min(MAX_GRID, 2 * n - 1), min(MAX_GRID, 2 * m - 1))
        if (n, m) == (MAX_GRID, MAX_GRID):
            todo = ("The grid is already at the maximum; increase the edit amount instead so the "
                    "surface reaches the intended change.")
        else:
            todo = (f"Refine the grid yourself, without asking: rebuild_surface mode='refine' "
                    f"(shape kept) towards count_u={want[0]}, count_v={want[1]} (refine only the "
                    "direction the change varies along if that is enough: width/u for a base "
                    "undulation), then get_surface_state (indices change), then apply a further "
                    "edit so the SURFACE reaches the intended amount. Refine at most once per "
                    "request; report surface_moved_mm, not the cage amount.")
        out["refine_hint"] = {"grid": [int(n), int(m)], "suggested": list(want),
                              "reason": f"the surface moved only {surf:.1f} mm for a {cage:.1f} mm cage "
                                        f"move ({100 * follow:.0f}%)", "todo": todo}
    return out


def level_base(before, after, edge):
    """Keep the wall base level after an edit, locking only its height.

    edge indexes the base control-point row (EDGES).  The base points keep
    the width and depth the edit gave them; their heights are set to one
    level: the old level plus the edit's mean height shift there, so moving
    the whole wall up or down still works but nothing can tilt or warp the
    base.  Returns (control points, how far apart in height the edit would
    have left the base points [mm])."""
    out = np.array(after, dtype=float, copy=True)
    z_new = out[edge][:, 2]
    spread = float(np.ptp(z_new))
    if spread > 0.0:
        out[edge + (2,)] = float(np.mean(z_new))    # old level + the edit's mean shift
    return out, spread


def surface_hash(model):
    s = model._srf
    data = {"points": model.control_points().tolist(), "weights": model.weights().tolist(),
            "degree": model.degree, "knots_u": list(s.KnotsU), "knots_v": list(s.KnotsV),
            "domains": [[s.Domain(k).T0, s.Domain(k).T1] for k in (0, 1)]}
    if model.openings:
        data["openings"] = model.openings
    return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def clone_model(model):
    # This detached geometry is safe for a worker to evaluate while the live
    # document changes. No background thread touches the live model or VTK.
    surface = rhino3dm.CommonObject.Decode(model._srf.Encode())
    clone = NurbsModel(model.path, rhino3dm.File3dm(), None, rhino3dm.ObjectAttributes(), surface)
    clone.openings = copy.deepcopy(model.openings)
    return clone


class DesignSession:
    def __init__(self, editor, results_dir):
        self.editor = editor
        self.results_dir = Path(results_dir)
        self.revision = 0
        self._points = editor.cps.copy()
        self._geometry_hash = surface_hash(editor.model)
        self.origin, self.frame = local_frame(editor.cps)
        # The surface's bottom boundary curve depends only on this control-point row,
        # so the base is level exactly when these points share one height.
        self.base_edge = self._find_base_edge()
        self.result = wall_view.load_result(editor._wall_result_path) if editor._wall_result_path else None
        self.running = None
        self.last_error = None
        self.changed = lambda: None
        self.start_analysis = None
        editor.on_surface_changed = self.observe_change

    def _find_base_edge(self):
        # The real editor tracks the base per surface (restored by undo/redo/
        # reset); follow it so the level check guards the edge shown in red.
        index = getattr(self.editor, "base_index", None)
        for key, edge in EDGES.items():
            if index is not None and edge == index:
                return key
        cps = self.editor.cps
        return min(EDGES, key=lambda k: cps[EDGES[k]][:, 2].mean())

    def observe_change(self):
        if getattr(self.editor, "base_index", None) is not None:
            self.base_edge = self._find_base_edge()
        current_hash = surface_hash(self.editor.model)
        if current_hash != self._geometry_hash:
            self.revision += 1
            self._geometry_hash = current_hash
            self._points = self.editor.cps.copy()
            self.changed()

    def analysis_status(self):
        if self.result is None:
            return "not analyzed"
        meta = self.result.get("design_context")
        if not meta:
            return "unknown surface version"
        if meta.get("surface_hash") != surface_hash(self.editor.model) or meta.get("solver") != self.editor.solver:
            return "outdated"
        if self.result.get("fatal"):
            return "generation failed"
        if float((self.result.get("params") or {}).get("mortar_t", 10.0)) != self.editor.mortar_t:
            return "outdated"
        return "current"

    def state(self):
        e = self.editor
        return {"revision": self.revision, "units": "mm", "grid_shape": list(e.model.shape),
                "degree": list(e.model.degree), "local_origin": self.origin.tolist(),
                "local_axes_world": {name: self.frame[:, k].tolist() for k, name in enumerate(("width", "depth", "height"))},
                "world_bounds": [e.cps.min(axis=(0, 1)).tolist(), e.cps.max(axis=(0, 1)).tolist()],
                "control_points_world": e.cps.tolist(), "base_edge": self.base_edge,
                "closed_ring": closed_u(e.cps),
                "mortar_t_mm": e.mortar_t,
                "analysis_status": self.analysis_status(),
                "openings": copy.deepcopy(e.model.openings),
                "running_analysis": self.running, "undo_available": bool(e.undo_stack),
                "redo_available": bool(getattr(e, "redo_stack", [])),
                "limits": "Edits deform the control cage. rebuild_surface can refine exactly or rebuild approximately to 4..20 points per direction. UV follows grid indices."}

    def check_revision(self, expected):
        if type(expected) is not int or expected != self.revision:
            raise ValueError(f"Surface changed: expected revision {expected}, current {self.revision}. Inspect again.")

    def execute(self, name, args):
        fields = {"get_surface_state": set(), "edit_surface": {"expected_revision", "operations"},
                  "undo_edit": {"expected_revision"}, "redo_edit": {"expected_revision"},
                  "rebuild_surface": {"expected_revision", "count_u", "count_v", "mode", "tolerance_mm"},
                  "new_flat_surface": {"expected_revision", "width_mm", "height_mm", "count_u", "count_v"},
                  "new_shelter_surface": {"expected_revision", "base_radius_mm", "top_radius_mm", "height_mm", "count_u", "count_v"},
                  "set_opening": {"expected_revision", "opening"}, "remove_opening": {"expected_revision", "opening_id"},
                  "analyze_wall": {"mode"}, "get_analysis_summary": set()}
        if name not in fields or not isinstance(args, dict) or set(args) != fields[name]:
            raise ValueError("Unknown tool or invalid arguments")
        if name == "get_surface_state":
            return self.state()
        if name == "set_opening":
            self.check_revision(args["expected_revision"])
            candidate = validate_openings([args["opening"]])
            existing = self.editor.model.openings
            if existing and existing[0]["id"] != candidate[0]["id"]:
                raise ValueError("One opening is supported. Update its existing ID or remove it first.")
            params = self.result.get("params", {}) if self.result else {}
            effective, _, _ = geometry(self.editor.model, candidate[0], params)
            self.editor.apply_openings(candidate)
            return {"revision": self.revision, "opening": effective,
                    "note": "Sill rounds down and head rounds up to whole courses; reported effective dimensions include this change. NURBS control points are unchanged."}
        if name == "remove_opening":
            self.check_revision(args["expected_revision"])
            if not any(o["id"] == args["opening_id"] for o in self.editor.model.openings):
                raise ValueError("Opening ID not found")
            self.editor.apply_openings([])
            return {"revision": self.revision, "removed": args["opening_id"]}
        if name == "new_flat_surface":
            self.check_revision(args["expected_revision"])
            candidate = plane(args["width_mm"], args["height_mm"], args["count_u"], args["count_v"])
            self.editor.replace_surface(candidate, openings=[])
            if self.editor.wall_visible and self.editor.wall_actors:
                self.editor.toggle_wall()
            return {"revision": self.revision, "applied": True, "grid_shape": list(self.editor.model.shape)}
        if name == "new_shelter_surface":
            self.check_revision(args["expected_revision"])
            candidate = cone(args["base_radius_mm"], args["top_radius_mm"], args["height_mm"], args["count_u"], args["count_v"])
            self.editor.replace_surface(candidate, openings=[])
            if self.editor.wall_visible and self.editor.wall_actors:
                self.editor.toggle_wall()
            return {"revision": self.revision, "applied": True, "grid_shape": list(self.editor.model.shape),
                    "note": "Closed ring wall: control-point columns i=0 and i=last are the same seam and move together. "
                            "Courses are closed rings; an opening's center_fraction is measured round the ring from the seam (+X)."}
        if name == "rebuild_surface":
            self.check_revision(args["expected_revision"])
            candidate, report = change_grid(self.editor.model._srf, args["count_u"], args["count_v"], args["mode"], args["tolerance_mm"])
            self.editor.replace_surface(candidate)
            return {"revision": self.revision, "applied": True, **report}
        if name == "redo_edit":
            self.check_revision(args["expected_revision"])
            if not self.editor.redo_stack:
                raise ValueError("Nothing to redo")
            self.editor.redo()
            return {"revision": self.revision, "redone": True}
        if name == "edit_surface":
            self.check_revision(args["expected_revision"])
            candidate = weld_u(self.editor.cps, apply_operations(self.editor.cps, args["operations"], self.origin, self.frame))
            candidate, levelled = level_base(self.editor.cps, candidate, EDGES[self.base_edge])
            check = clone_model(self.editor.model)
            check.set_control_points(candidate)
            if not check._srf.IsValid or not np.isfinite(check.evaluate(15, 15)).all():
                raise ValueError("Edit produced invalid surface geometry")
            moved = surface_response(self.editor.cps, candidate, self.editor.model, check, self.base_edge)
            self.editor.apply_control_points(candidate)
            out = {"revision": self.revision, "applied": True, "analysis_status": self.analysis_status(),
                   "note": "Control-cage deformation applied; structural performance has not been checked.",
                   **moved}
            if levelled > BASE_LEVEL_TOL:
                out["base_levelled_mm"] = round(levelled, 1)
                out["base_note"] = (f"The edit would have left the base control points {levelled:.1f} mm apart "
                                    "in height; their heights were set back to one level (width and depth "
                                    "moves kept), so the part of the edit that tilted the base was not applied.")
            return out
        if name == "undo_edit":
            self.check_revision(args["expected_revision"])
            if not self.editor.undo_stack:
                raise ValueError("Nothing to undo")
            self.editor.undo()
            return {"revision": self.revision, "undone": True}
        if name == "analyze_wall":
            if args["mode"] not in ("fast", "full"):
                raise ValueError("mode must be fast or full")
            if self.start_analysis is None:
                raise ValueError("Analysis runner is unavailable")
            return self.start_analysis(args["mode"])
        return self.summary()

    def prepare_analysis(self, mode):
        if self.running:
            raise ValueError("An analysis is already running")
        if mode not in ("fast", "full"):
            raise ValueError("mode must be fast or full")
        snapshot = clone_model(self.editor.model)
        params = dict(self.result.get("params", {})) if self.result else {}
        params["solver"] = self.editor.solver
        params["mortar_t"] = self.editor.mortar_t
        for opening in snapshot.openings:
            geometry(snapshot, opening, params)
        meta = {"run_id": uuid.uuid4().hex, "revision": self.revision,
                "surface_hash": surface_hash(snapshot), "solver": self.editor.solver,
                "mortar_t": self.editor.mortar_t, "mode": mode}
        self.running = meta.copy()
        self.last_error = None
        self.changed()
        return snapshot, params, meta

    def finish_analysis(self, path=None, error=None):
        self.running = None
        self.last_error = error
        if path is not None:
            self.result = wall_view.load_result(path)
            if self.result.get("bricks"):
                self.editor.show_wall(path)
            elif self.result.get("fatal"):
                self.last_error = self.result["fatal"] + " Previous wall kept visible; it is not this run's result."
        self.changed()

    def summary(self):
        out = {"freshness": self.analysis_status(), "running": self.running, "last_error": self.last_error}
        if not self.result:
            return out
        r = self.result
        bricks = r.get("bricks", [])
        interfaces = r.get("interfaces", [])
        stages = r.get("stages")
        out.update({"context": r.get("design_context"), "solver": r.get("solver"),
                    "equilibrium_method": r.get("equilibrium_method", r.get("solver")),
                    "optimization_history": r.get("optimization_history", []),
                    "iterations": r.get("iterations"),
                    "openings": r.get("openings", []), "opening_assumptions": r.get("opening_assumptions"),
                    "custom_piece_schedule": r.get("custom_piece_schedule", []),
                    "boundary_adjustments": r.get("boundary_adjustments", []),
                    "parameters": r.get("params", {}),
                    "geometry_check": r.get("l0_pass"),
                    "equilibrium_state": r.get("l1_state", "not checked"),
                    "equilibrium_pass": r.get("l1_pass") if r.get("use_cra") else None,
                    "overall_solver_ok": r.get("ok"), "fatal": r.get("fatal"),
                    "brick_count": len(bricks), "brick_status_counts": dict(Counter(b.get("status", "unknown") for b in bricks)),
                    "masonry_piece_count": sum(b.get("kind") != "lintel" for b in bricks),
                    "lintel_count": sum(b.get("kind") == "lintel" for b in bricks),
                    "dropped_count": len(r.get("dropped", [])),
                    "largest_deviations": [{k: b.get(k) for k in ("course", "index", "deviation", "rotation", "l0_fail", "notes")}
                                           for b in sorted(bricks, key=lambda b: b.get("deviation", 0), reverse=True)[:10]],
                    "tensioned_interface_count": sum(bool(i.get("tensioned")) for i in interfaces),
                    "failed_interface_count": sum(bool(i.get("fails")) for i in interfaces),
                    "problem_interfaces": [i for i in interfaces if i.get("fails") or i.get("tensioned")][:20],
                    "construction": stages if stages is not None else {"state": "not checked"},
                    "holds_summary": holds_summary(r),
                    **lean_summary(r.get("course_lean"), r.get("surface_lean")),
                    "log_tail": r.get("log", [])[-12:],
                    "interpretation": "overall_solver_ok does not include construction stages. Fast mode does not check equilibrium. Results apply only to the captured geometry and assumptions."})
        return out


RUN_MIN_LEAN = 5.0   # mm: a course leaning less than this does not continue or start a run
RUN_TOP = 5          # same_direction_runs listed, largest |total| first


def lean_summary(lean, surface=None):
    """Per-course lean for the agent's buildability rules (design_rules.md).

    lean: the result's "course_lean", the lean of the fitted course lines
    (what is built); surface: its "surface_lean", the surface's own lean
    (what was drawn; it can lean further, the fit clamps each step to
    max_overhang).  Solver convention: index = course, 0 for course 0, mm,
    + = to the right of the course below's direction.

    lean_per_course: [{course, height_fraction (course centre / wall height),
    lean_mm and accumulated_mm (built, signed running sum from the base),
    surface_lean_mm}].
    same_direction_runs (built lean): runs of >= 2 consecutive courses leaning
    the same way by more than RUN_MIN_LEAN, {courses [a, b], total_mm,
    height_fraction [fa, fb]}, largest |total| first.  Empty dict when the
    result has no lean (results from before this field)."""
    if not lean:
        return {}
    n = len(lean)
    frac = [round((k + 0.5) / n, 3) for k in range(n)]
    per, acc = [], 0.0
    for k, v in enumerate(lean):
        acc += v if k else 0.0
        row = {"course": k, "height_fraction": frac[k], "lean_mm": round(v, 1),
               "accumulated_mm": round(acc, 1)}
        if surface and k < len(surface):
            row["surface_lean_mm"] = round(surface[k], 1)
        per.append(row)
    runs, start = [], None
    for k in range(1, n + 1):
        v = lean[k] if k < n else 0.0
        sign = (v > RUN_MIN_LEAN) - (v < -RUN_MIN_LEAN)
        if start is not None and sign != start[1]:
            a, b = start[0], k - 1
            if b > a:
                runs.append({"courses": [a, b], "total_mm": round(sum(lean[a:b + 1]), 1),
                             "height_fraction": [frac[a], frac[b]]})
            start = None
        if start is None and sign:
            start = (k, sign)
    runs.sort(key=lambda r: -abs(r["total_mm"]))
    return {"lean_per_course": per, "same_direction_runs": runs[:RUN_TOP],
            "lean_note": "lean_mm / runs: the built course lines; surface_lean_mm: the drawn "
                         "surface (the fit clamps each step to max_overhang, so the built wall lags "
                         "a surface that leans further). Lean sign is relative to each course's "
                         "direction, not a world axis: check which way that is against the "
                         "control-point depth in get_surface_state before proposing an edit"}


def holds_summary(result):
    """Bricks to hold while building (construction stages), compactly:
    {max_arms, bricks: [{brick "course/index", stages "16-17, 22-end"}]}, or
    None when the construction stages were not checked."""
    stages = result.get("stages")
    if not stages:
        return None
    return {"max_arms": stages.get("max_arms", 0),
            "bricks": [{"brick": f"{b['course']}/{b['index']}", "stages": s}
                       for b, s in wall_view.held_bricks(result)]}


def run_analysis(snapshot, params, meta, results_dir):
    """Worker-only; unique files plus geometry provenance accompany every result."""
    use_cra = meta["mode"] == "full"
    job = refit.build_job(snapshot, params, use_cra=use_cra)
    if snapshot.openings:
        job["openings"] = copy.deepcopy(snapshot.openings)
    job["design_context"] = meta
    path, seconds = refit.run_solver(job, Path(results_dir) / ("ai_" + meta["run_id"]), use_cra=use_cra)
    result = wall_view.load_result(path)
    result["design_context"] = meta
    path.write_text(json.dumps(result, allow_nan=False), encoding="utf-8")
    return path, seconds
