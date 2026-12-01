"""PyVista GUI: edit a NURBS surface by dragging its control points.

Interaction
-----------
- Drag an orange sphere to move that control point. Only the degree+1
  surrounding spans change (locality of NURBS).
- Sliders on the right scale the surface about its original centroid
  (affine map on CPs == exact scale of the surface).  The "mortar t"
  slider sets the bed joint thickness [mm] the next 'a' re-fit uses
  (0 = dry stack).
- Keys:
    x / y / z   constrain drags to that world axis
    g           free drag (no constraint)
    u           undo
    b           reset all edits back to the loaded state
    s           save (overwrites the .3dm; writes <name>.3dm.orig first)
    a           re-fit the brick wall to the current surface (runs the solver)
    l           L1 solver for 'a': rbe (start) / cra_penalty
    r           reset camera,  q  quit

Run from the gui/ folder:
    python -m surface_editor [path.3dm] [-r result.json]

The fitted brick wall from the latest analysis (newest *_result.json in
../results) is overlaid automatically; hide/show it with 'v'.
"""

from __future__ import annotations

import sys
import copy
import threading
import time
from pathlib import Path

import numpy as np
import pyvista as pv
import rhino3dm

from .model import NurbsModel
from . import refit, wall_view
from .topology import closed_u, weld_u

AXIS_IDX = {"x": 0, "y": 1, "z": 2}
L1_SOLVERS = ("rbe", "cra_penalty")  # pc/params.py SOLVERS; first = start value
UNDO_CAP = 64
MAX_CPS = 40  # per grid direction
ENGAGE_GAP = 0.6  # seconds of silence before a new drag counts as a new gesture


def _project_root() -> Path:
    """optionA_test/ (the parent of this package's gui/ folder)."""
    return Path(__file__).resolve().parent.parent.parent


class SurfaceEditor:
    def __init__(
        self,
        path: str | Path | None = None,
        res: int = 60,
        off_screen: bool = False,
        result_path: str | Path | None = None,
        plotter=None,
    ) -> None:
        self._external_plotter = plotter
        self.on_surface_changed = None
        self.res = res
        self.model = NurbsModel.load(path) if path is not None else NurbsModel.flat()
        self.cps = self.model.control_points()  # (n, m, 3) source of truth
        self.pivot = self.cps.reshape(-1, 3).mean(axis=0)

        # Whole-surface snapshots (see _snapshot), so undo/redo also covers
        # edits that change the control grid.
        self.undo_stack: list[dict] = []
        self.redo_stack: list[dict] = []
        self._gesture_active = False
        self.axis_lock: str | None = None
        self.soft = 0.0  # 0 = move single CP only
        self.scales = np.array([1.0, 1.0, 1.0])
        self.drag_index: int | None = None
        self.last_event = time.perf_counter()
        self._guard = False  # re-entrancy guard for SetCenter from callbacks
        self.initial_state = self._snapshot()
        # Overrides the solver copied from a previous result: those store every
        # resolved param, so a default change would otherwise never reach 'a'.
        self.solver = L1_SOLVERS[0]
        self.mortar_t = 10.0   # bed joint [mm] for the next 'a' (mortar slider)
        self.mortar_slider = None
        self.handles_visible = True

        self._build_scene(off_screen)
        self.wall_actors: list = []
        self.wall_visible = True
        self.wall_label = ""
        # bricks the construction-stage check says must be held while
        # building (key h / the AI window's checkbox)
        self.hold_actors: list = []
        self.show_holds = True
        self.hold_label = ""
        self._wall_result_path: Path | None = None
        self._refit_busy = False
        self._refit_done = False
        self._refit_error: str | None = None
        self._refit_result_path: Path | None = None
        self._refit_seconds = 0.0
        if result_path is not None:
            self.show_wall(result_path)
        elif path is not None:
            latest = wall_view.find_latest_result(_project_root())
            if latest is not None:
                self.show_wall(latest)

    # ----------------------------------------------------------------- scene
    def _build_scene(self, off_screen: bool) -> None:
        p = self._external_plotter if self._external_plotter is not None else pv.Plotter(off_screen=off_screen, window_size=(1500, 950), title="NURBS Surface Editor")

        # shaded surface (StructuredGrid, points updated in place each frame)
        pts = self.model.evaluate(self.res, self.res)
        grid = pv.StructuredGrid(pts[..., 0], pts[..., 1], pts[..., 2])
        # whatever flatten order StructuredGrid used, keep using the same one
        self.flat_order = "C" if np.allclose(grid.points, pts.reshape(-1, 3)) else "F"
        p.add_mesh(
            grid,
            color="lightsteelblue",
            opacity=0.7,
            smooth_shading=True,
            show_edges=False,
            render_lines_as_tubes=False,
        )
        self.grid = grid
        # The base is the lowest boundary curve of the loaded surface.
        self.base_index = self._find_base(pts)
        self.base_line = pv.lines_from_points(pts[self.base_index])
        p.add_mesh(self.base_line, color="crimson", line_width=5, render_lines_as_tubes=True, name="base_edge")
        self.plotter = p
        self._build_cage()

        # sliders (right edge, stacked): surface scale, soft pull, bed joint
        self.sliders = []
        for k, (label, lo, hi, init, cb) in enumerate(
            [
                ("scale X", 0.5, 1.5, 1.0, self._mk_scale_cb(0)),
                ("scale Y", 0.5, 1.5, 1.0, self._mk_scale_cb(1)),
                ("scale Z", 0.5, 1.5, 1.0, self._mk_scale_cb(2)),
                ("soft pull", 0.0, 1.0, 0.0, self._soft_cb),
                ("mortar t", 0.0, 30.0, self.mortar_t, self._mortar_cb),
            ]
        ):
            y = 0.92 - 0.09 * k
            w = p.add_slider_widget(
                cb,
                rng=[lo, hi],
                value=init,
                title=label,
                pointa=(0.84, y),
                pointb=(0.99, y),
                interaction_event="always",
                style="modern",
            )
            if label.startswith("scale"):
                w.AddObserver("StartInteractionEvent", self._begin_interaction)
                w.AddObserver("EndInteractionEvent", self._end_interaction)
            self.sliders.append(w)
            if label == "mortar t":
                self.mortar_slider = w

        # keys
        p.add_key_event("x", lambda: self._set_lock("x"))
        p.add_key_event("y", lambda: self._set_lock("y"))
        p.add_key_event("z", lambda: self._set_lock("z"))
        p.add_key_event("g", lambda: self._set_lock(None))
        p.add_key_event("u", self.undo)
        p.add_key_event("b", self.reset)
        p.add_key_event("s", self.save)
        p.add_key_event("v", self.toggle_wall)
        p.add_key_event("h", lambda: self.hold_key())   # late-bound: the AI window replaces hold_key
        p.add_key_event("a", self.start_refit)
        p.add_key_event("l", self.toggle_solver)

        p.add_text(
            "drag orange spheres = move CP\n"
            "x/y/z: axis lock   g: free\n"
            "u: undo   b: reset edits\n"
            "v: toggle fitted wall\n"
            "h: highlight bricks to hold (magenta)\n"
            "a: re-fit bricks to current surface\n"
            "l: L1 solver rbe / cra_penalty\n"
            "mortar t slider: bed joint used by 'a'\n"
            "s: save .3dm   r: reset view   q: quit",
            position="upper_left",
            font_size=11,
            name="help",
        )
        self._status(f"loaded (L1 solver: {self.solver})")

    @staticmethod
    def _find_base(pts: np.ndarray):
        """Index of the lowest boundary curve of the evaluated (res, res, 3) grid."""
        edges = [(slice(None), 0), (slice(None), -1), (0, slice(None)), (-1, slice(None))]
        return min(edges, key=lambda e: pts[e][:, 2].mean())

    def _build_cage(self) -> None:
        """(Re)create the control polygon and one draggable handle per CP,
        e.g. when the control grid changes."""
        p = self.plotter
        self.n, self.m = self.cps.shape[:2]
        poly = pv.PolyData(self.cps.reshape(-1, 3))
        segs: list[int] = []
        for i in range(self.n):
            for j in range(self.m):
                if i + 1 < self.n:
                    segs += [2, self._flat(i, j), self._flat(i + 1, j)]
                if j + 1 < self.m:
                    segs += [2, self._flat(i, j), self._flat(i, j + 1)]
        poly.lines = np.array(segs)
        self.cp_actor = p.add_mesh(poly, color="dimgray", line_width=2, render_lines_as_tubes=True, name="cp_poly")
        self.cp_poly = poly
        p.widgets.clear_sphere_widgets()
        if not self.handles_visible:
            self.cp_actor.SetVisibility(False)
            return
        # handle size follows the current surface (a new design can be another size)
        diag = np.linalg.norm(
            self.cps.reshape(-1, 3).max(axis=0) - self.cps.reshape(-1, 3).min(axis=0)
        )
        self.handle_radius = max(diag * 0.012, 1.0)
        p.add_sphere_widget(
            self.on_drag,
            center=self.cps.reshape(-1, 3),
            radius=self.handle_radius,
            color="darkorange",
            selected_color="magenta",
            test_callback=False,
            interaction_event="always",
            pass_widget=True,
        )
        # one undo step per whole drag gesture
        for w in p.widgets.sphere_widgets:
            w.AddObserver("StartInteractionEvent", self._begin_interaction)
            w.AddObserver("EndInteractionEvent", self._end_interaction)

    # --------------------------------------------------------------- helpers
    def _flat(self, i: int, j: int) -> int:
        return i * self.m + j

    def _status(self, msg: str) -> None:
        self.plotter.add_text(msg, position="lower_left", font_size=11, name="status")

    def _set_lock(self, axis: str | None) -> None:
        self.axis_lock = axis
        self._status(f"drag axis: {axis or 'free'}")

    def _push_undo(self, state: dict | None = None) -> None:
        self.undo_stack.append(self._snapshot() if state is None else state)
        self.redo_stack.clear()
        if len(self.undo_stack) > UNDO_CAP:
            self.undo_stack.pop(0)

    def _snapshot(self):
        # The base edge belongs to the surface: undo/redo/reset restore it with
        # the geometry.  None (snapshot taken before the scene exists) = detect
        # it again from that surface on restore.
        return {"surface": self.model._srf.Encode(), "pivot": self.pivot.copy(),
                "scales": self.scales.copy(), "base_index": getattr(self, "base_index", None),
                "openings": copy.deepcopy(self.model.openings)}

    def _restore(self, state):
        self.model._srf = rhino3dm.CommonObject.Decode(state["surface"])
        self.model.openings = copy.deepcopy(state.get("openings", []))
        self.cps = self.model.control_points()
        shape_changed = (self.n, self.m) != self.model.shape
        self.n, self.m = self.model.shape
        self.pivot = state["pivot"].copy()
        self._reset_scales(state["scales"])
        base = state.get("base_index")
        self.base_index = base if base is not None else self._find_base(self.model.evaluate(self.res, self.res))
        if shape_changed:
            self._build_cage()
        self._gesture_active = False
        self.drag_index = None
        self._sync_scene()
        self.plotter.render()

    def replace_surface(self, surface, openings=None):
        if not isinstance(surface, rhino3dm.NurbsSurface) or not surface.IsValid:
            raise ValueError("Expected a valid NURBS surface")
        self._push_undo()
        points = [surface.Points.GetPoint(i, j) for i in range(surface.Points.CountU) for j in range(surface.Points.CountV)]
        pivot = np.array([[p.X, p.Y, p.Z] for p in points]).mean(axis=0)
        # base_index None: a new design can have its base on another boundary
        self._restore({"surface": surface.Encode(), "pivot": pivot, "scales": np.ones(3), "base_index": None,
                       "openings": self.model.openings if openings is None else openings})
        self._build_cage()  # handle size follows the new surface
        self.plotter.render()

    def apply_openings(self, openings):
        self._push_undo()
        self.model.openings = copy.deepcopy(openings)
        if self.on_surface_changed:
            self.on_surface_changed()
        self.plotter.render()

    def _begin_interaction(self, *_):
        if not self._guard and not self._gesture_active:
            self._push_undo()
            self._gesture_active = True

    def _end_interaction(self, *_):
        self._gesture_active = False

    def _sync_scene(self) -> None:
        """Push self.cps into model, surface mesh, control polygon and handles.
        A closed ring (shelter) stays closed: its two seam columns are welded."""
        self.cps = weld_u(self.model.control_points(), self.cps)
        self.model.set_control_points(self.cps)
        pts = self.model.evaluate(self.res, self.res)
        self.grid.points = pts.reshape(-1, 3, order=self.flat_order)
        self.base_line.points = pts[self.base_index]
        self.cp_poly.points = self.cps.reshape(-1, 3)
        if not self._guard:
            self._guard = True
            try:
                for w, c in zip(self.plotter.widgets.sphere_widgets, self.cps.reshape(-1, 3)):
                    w.SetCenter(tuple(float(v) for v in c))
            finally:
                self._guard = False

        if self.on_surface_changed is not None:
            self.on_surface_changed()

    def apply_control_points(self, cps: np.ndarray) -> None:
        """One atomic, undoable edit, shared by programmatic editing tools."""
        cps = np.asarray(cps, dtype=float)
        if cps.shape != self.cps.shape or not np.isfinite(cps).all():
            raise ValueError("control points must have the existing shape and finite coordinates")
        if np.array_equal(cps, self.cps):
            return
        previous = self.cps.copy()
        self._push_undo()
        try:
            self.cps = cps.copy()
            self._reset_scales()
            self._sync_scene()
        except Exception:
            self.cps = previous
            self.undo_stack.pop()
            self._sync_scene()
            raise
        self.drag_index = None
        self.last_event = 0.0
        self.plotter.render()

    # -------------------------------------------------------------- dragging
    def on_drag(self, point, index, widget) -> None:
        if self._guard:
            return
        now = time.perf_counter()
        if not self._gesture_active:
            self._push_undo()
        self.drag_index = index
        self.last_event = now

        i, j = divmod(int(index), self.m)
        new = np.asarray(point, dtype=float)
        orig = self.cps[i, j].copy()

        if self.axis_lock:
            axis = np.zeros(3)
            axis[AXIS_IDX[self.axis_lock]] = 1.0
            new = orig + axis * float(np.dot(new - orig, axis))

        delta = new - orig
        ring = closed_u(self.cps)  # before the move opens the seam
        self.cps[i, j] = new
        if self.soft > 1e-3:
            ii, jj = np.meshgrid(np.arange(self.n), np.arange(self.m), indexing="ij")
            di = np.abs(ii - i)
            if ring:
                # round the ring: the last column is the first one again
                di = np.minimum(di % (self.n - 1), (self.n - 1) - di % (self.n - 1))
            d2 = di ** 2 + (jj - j) ** 2
            sigma = 0.4 + self.soft * 0.8  # tight: a 6x6 grid has no far CPs
            w = np.exp(-d2 / (2.0 * sigma**2))
            w[i, j] = 0.0  # center already moved
            self.cps += delta[None, None, :] * w[..., None]

        self._sync_scene()

    # ----------------------------------------------------------------- scale
    def _mk_scale_cb(self, axis: int):
        def cb(value):
            if self._guard:
                return
            v = float(value)
            if abs(v - self.scales[axis]) < 1e-9:
                return
            now = time.perf_counter()
            if not self._gesture_active:
                self._push_undo()
            self.last_event = now
            ratio = v / self.scales[axis]
            self.scales[axis] = v
            self.cps = (self.cps - self.pivot) * [ratio if k == axis else 1.0 for k in range(3)] + self.pivot
            self._sync_scene()

        return cb

    def _soft_cb(self, value):
        self.soft = float(value)

    def _mortar_cb(self, value):
        if self._guard:
            return
        self.mortar_t = float(value)

    def set_mortar_t(self, t: float) -> None:
        """Set the bed joint thickness [mm] and move the slider to it."""
        self.mortar_t = float(t)
        if self.mortar_slider is not None:
            self._guard = True
            try:
                self.mortar_slider.GetRepresentation().SetValue(self.mortar_t)
            finally:
                self._guard = False

    # ------------------------------------------------------------- undo/reset
    def toggle_handles(self) -> None:
        self.handles_visible = not self.handles_visible
        self._build_cage()
        self.plotter.render()
        self._status("handles shown" if self.handles_visible else "handles hidden (toggle again to edit by dragging)")

    def undo(self) -> None:
        if not self.undo_stack:
            self._status("nothing to undo")
            return
        self.redo_stack.append(self._snapshot())
        self._restore(self.undo_stack.pop())
        self._status(f"undo ({len(self.undo_stack)} left)")

    def reset(self) -> None:
        self._push_undo()
        self._restore(self.initial_state)
        self._status("reset to loaded state")

    def redo(self):
        if not self.redo_stack:
            self._status("nothing to redo")
            return
        self.undo_stack.append(self._snapshot())
        self._restore(self.redo_stack.pop())
        self._status("redo")

    def _reset_scales(self, values=None) -> None:
        self.scales[:] = np.ones(3) if values is None else values
        for k, w in enumerate(self.sliders[:3]):
            rep = w.GetRepresentation()
            self._guard = True
            try:
                rep.SetValue(float(self.scales[k]))
            finally:
                self._guard = False

    # ------------------------------------------------------------------ save
    def save(self) -> None:
        try:
            out = self.model.save()
        except Exception as exc:  # noqa: BLE001
            self._status(f"save FAILED: {exc}")
            return
        self._status(f"saved -> {out}")

    # ------------------------------------------------------------------- wall
    def show_wall(self, result_path: str | Path) -> None:
        """Overlay the fitted brick wall from a physics_check result JSON."""
        for a in self.wall_actors:
            self.plotter.remove_actor(a)
        self.wall_actors = []
        result = wall_view.load_result(result_path)
        self._wall_result_path = Path(result_path)
        params = result.get("params") or {}
        if "mortar_t" in params:
            self.set_mortar_t(float(params["mortar_t"]))
        for status, mesh in wall_view.build_wall_meshes(result):
            a = self.plotter.add_mesh(
                mesh,
                color=wall_view.STATUS_COLORS.get(status, "gray"),
                opacity=0.95,
                name=f"wall_{status}",
                smooth_shading=True,
            )
            self.wall_actors.append(a)
        markers = wall_view.interface_markers(result)
        if markers is not None:
            a = self.plotter.add_mesh(
                markers.glyph(geom=pv.Sphere(radius=15.0), orient=False),
                color=wall_view.MARKER_COLOR,
                name="wall_tension",
            )
            self.wall_actors.append(a)
        self.wall_visible = True
        self.wall_label = wall_view.result_summary(result, result_path)
        self._show_holds_of(result)
        self._status(f"wall: {self.wall_label}" + (f" · {self.hold_label}" if self.hold_label else ""))

    def _show_holds_of(self, result: dict) -> None:
        """Highlight the bricks to hold (result["stages"]["holds"]): a
        magenta box around each, labelled with the stages it is held for."""
        for a in self.hold_actors:
            self.plotter.remove_actor(a)
        self.hold_actors = []
        self.hold_label = wall_view.hold_summary(result)
        hold = wall_view.hold_mesh(result)
        if hold is None:
            return
        boxes, pts, labels = hold
        self.hold_actors.append(self.plotter.add_mesh(
            boxes, color=wall_view.HOLD_COLOR, opacity=0.9, name="wall_hold", smooth_shading=True))
        self.hold_actors.append(self.plotter.add_point_labels(
            pts, labels, name="wall_hold_labels", font_size=12, text_color="#5b0a5b",
            point_color=wall_view.HOLD_COLOR, point_size=8, shape_opacity=0.75,
            always_visible=True))
        self._apply_hold_visibility()

    def _apply_hold_visibility(self) -> None:
        for a in self.hold_actors:
            if a is not None:
                a.SetVisibility(self.wall_visible and self.show_holds)

    def hold_key(self) -> None:
        """Key h: flip the hold highlight (ai_app routes it through its checkbox)."""
        self.set_show_holds(not self.show_holds)

    def set_show_holds(self, on: bool) -> None:
        """Show or hide the highlight of the bricks to hold."""
        self.show_holds = bool(on)
        self._apply_hold_visibility()
        self.plotter.render()
        if not self.hold_actors:
            self._status(self.hold_label or "no construction-stage result to show holds from")
        else:
            self._status(("bricks to hold shown: " if self.show_holds else "bricks to hold hidden: ")
                         + self.hold_label)

    def toggle_wall(self) -> None:
        if not self.wall_actors:
            self._status("no wall loaded")
            return
        self.wall_visible = not self.wall_visible
        for a in self.wall_actors:
            if a is not None:
                a.SetVisibility(self.wall_visible)
        self._apply_hold_visibility()
        self.plotter.render()
        self._status(f"wall {'shown' if self.wall_visible else 'hidden'}: {self.wall_label}")

    # ------------------------------------------------------------------ refit
    def start_refit(self) -> None:
        """Re-fit the brick wall to the CURRENT surface (key 'a').

        Sections are extracted synchronously (~0.5 s), the solver runs in a
        background thread (~20-90 s), a timer swaps in the new wall when done.
        """
        if self._refit_busy:
            self._status("fit already running...")
            return
        params, source = self._refit_params()
        self._status("extracting sections from current surface...")
        try:
            job = refit.build_job(self.model, params, use_cra=True)
        except Exception as exc:  # noqa: BLE001
            self._refit_error = str(exc)
            self._status(f"refit FAILED: {exc}")
            return
        self._refit_busy = True
        self._refit_done = False
        self._refit_error = None
        self._status(f"fitting bricks to current surface "
                     f"(L1 {self.solver}, mortar {self.mortar_t:g} mm, params from {source})...")

        def worker():
            try:
                path, secs = refit.run_solver(job, _project_root() / "results", use_cra=True)
                self._refit_result_path = path
                self._refit_seconds = secs
            except Exception as exc:  # noqa: BLE001
                self._refit_error = str(exc)
            finally:
                self._refit_done = True

        threading.Thread(target=worker, daemon=True).start()

    def _refit_params(self) -> tuple[dict, str]:
        """(params, source label) for the next 'a': the params of the wall
        currently shown (no earlier result: an empty dict, so the solver uses
        its pc/params.py defaults), with the GUI's own picks on top -- the
        'l' solver and the mortar t slider.  Results store every resolved
        param, so without these overrides a GUI change would never reach 'a'.
        """
        src = self._wall_result_path or wall_view.find_latest_result(_project_root())
        params = wall_view.load_result(src)["params"] if src is not None else {}
        source = Path(src).stem if src is not None else "solver defaults"
        return {**params, "solver": self.solver, "mortar_t": self.mortar_t}, source

    def toggle_solver(self) -> None:
        i = L1_SOLVERS.index(self.solver)
        self.solver = L1_SOLVERS[(i + 1) % len(L1_SOLVERS)]
        self._status(f"L1 solver for next 'a': {self.solver}")

    def _poll_refit(self, _step=None) -> None:
        """Timer callback (GUI thread): swap in the new wall when the solver ends."""
        if not (self._refit_busy and self._refit_done):
            return
        self._refit_busy = False
        self._refit_done = False
        if self._refit_error is not None:
            self._status(f"refit FAILED: {self._refit_error[:120]}")
            return
        self.show_wall(self._refit_result_path)
        result = wall_view.load_result(self._refit_result_path)
        state = "PASS" if result.get("ok") else "FAIL"
        self._status(f"refit done in {self._refit_seconds:.0f} s: "
                     f"{len(result.get('bricks', []))} bricks, {state}")

    # ------------------------------------------------------------------- run
    def show(self) -> None:
        self.plotter.add_axes()
        self.plotter.camera_position = "iso"
        # A timer created before show() never fires on Windows (pyvista 0.49),
        # so start the refit poll timer after the window's first render.
        rw = self.plotter.render_window
        obs = None

        def start_poll_timer(_obj, _event):
            rw.RemoveObserver(obs)
            self.plotter.add_timer_event(max_steps=10**9, duration=500,
                                          callback=self._poll_refit)

        obs = rw.AddObserver("EndEvent", start_poll_timer)
        self.plotter.show()


def startup_surface() -> Path | None:
    """Surface opened when no path is given: the double-curved reference
    surface (Reference Surface_1.3dm, as in physics_check3).  A design edited
    from it starts from a shape the bond and checks are known to handle; a
    flat start invites shapes that lean too far to solve.  None (no file) ->
    a new flat wall."""
    candidate = _project_root() / "Reference Surface_1.3dm"
    return candidate if candidate.exists() else None


def default_file() -> Path:
    here = Path(__file__).resolve().parent          # gui/surface_editor
    root = here.parent.parent                       # optionA_test/
    candidate = root / "Reference Surface_1.3dm"
    if candidate.exists():
        return candidate
    for base in (root, here.parent, Path.cwd()):
        matches = [p for p in sorted(base.glob("*.3dm")) if p.suffix == ".3dm"]
        if matches:
            return matches[0]
    raise SystemExit("no .3dm found; pass a path: python -m surface_editor <file.3dm>")


def main(argv: list[str] | None = None) -> None:
    argv = sys.argv[1:] if argv is None else argv
    result_path: str | None = None
    surface_args: list[str] = []
    it = iter(argv)
    for a in it:
        if a in ("-r", "--result"):
            try:
                result_path = next(it)
            except StopIteration:
                raise SystemExit("--result needs a path") from None
        else:
            surface_args.append(a)
    path = Path(surface_args[0]) if surface_args else startup_surface()
    editor = SurfaceEditor(path, result_path=result_path)
    editor.show()


if __name__ == "__main__":
    main()
