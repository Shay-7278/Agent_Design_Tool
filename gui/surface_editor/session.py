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
                  "add_control_points": {"expected_revision", "direction", "per_span"},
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
            base_z = candidate[EDGES[self.base_edge]][:, 2]
            if np.ptp(base_z) > BASE_LEVEL_TOL:
                raise ValueError(
                    f"Edit rejected: the wall base (control points with {self.base_edge}) must stay level so "
                    f"brick courses can be fitted, but this edit leaves them spanning {np.ptp(base_z):.1f} mm in "
                    "height. Nothing was changed. Keep the base row at one height, e.g. use keep_boundary, "
                    "or set_points to give every base point the same z.")
            check = clone_model(self.editor.model)
            check.set_control_points(candidate)
            if not check._srf.IsValid or not np.isfinite(check.evaluate(15, 15)).all():
                raise ValueError("Edit produced invalid surface geometry")
            self.editor.apply_control_points(candidate)
            return {"revision": self.revision, "applied": True, "analysis_status": self.analysis_status(),
                    "note": "Control-cage deformation applied; structural performance has not been checked."}
        if name == "add_control_points":
            self.check_revision(args["expected_revision"])
            if args["direction"] not in ("width", "height"):
                raise ValueError("direction must be width or height")
            self.editor.add_control_points(0 if args["direction"] == "width" else 1, args["per_span"])
            return {"revision": self.revision, "grid_shape": list(self.editor.cps.shape[:2]),
                    "note": "Surface shape unchanged, but control-point indices changed. "
                            "Call get_surface_state before set_points or index-based edits."}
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
                    "log_tail": r.get("log", [])[-12:],
                    "interpretation": "overall_solver_ok does not include construction stages. Fast mode does not check equilibrium. Results apply only to the captured geometry and assumptions."})
        return out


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
