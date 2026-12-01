"""GUI smoke test for closed shelters and opening a Rhino file (real solver, no API charges).

Run from gui/:  uv run --project .. python -m surface_editor.smoke_shelter
"""
from pathlib import Path
import tempfile

import numpy as np
from PySide6 import QtWidgets

from .ai_app import MainWindow
from .editor import _project_root
from .smoke_ai import pump
from .topology import closed_u


def main():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    app.setStyle("Fusion")
    w = MainWindow()
    try:
        w.show()
        app.processEvents()
        s = w.session
        s.execute("new_shelter_surface", {"expected_revision": s.revision, "base_radius_mm": 1000,
                                          "top_radius_mm": 950, "height_mm": 900, "count_u": 13, "count_v": 5})
        assert s.state()["closed_ring"] and closed_u(w.editor.cps)
        assert len(w.plotter.widgets.sphere_widgets) == 13*5

        # drag a seam handle (column 0): its twin in the last column follows
        m = w.editor.m
        before = w.editor.cps.copy()
        w.editor.on_drag(before[0, 2]+[0, 0, 40], 2, None)
        assert closed_u(w.editor.cps), "seam opened by a drag"
        np.testing.assert_allclose(w.editor.cps[-1, 2], before[0, 2]+[0, 0, 40])
        w.editor._end_interaction()
        w.editor.undo()
        np.testing.assert_allclose(w.editor.cps, before)

        # an AI edit that moves only one seam column is welded too
        cps = w.editor.cps.copy()
        s.execute("edit_surface", {"expected_revision": s.revision, "operations": [
            {"kind": "set_points", "points": [{"i": 0, "j": 3, "position": (cps[0, 3]+[30, 0, 0]).tolist()}]}]})
        assert closed_u(w.editor.cps)
        w.editor.undo()
        print("PASS shelter creation, seam weld on drag and AI edit, undo", flush=True)

        o = {"id": "window-1", "center_fraction": .5, "width_mm": 200, "height_mm": 260, "sill_mm": 300,
             "lintel": True, "bearing_mm": 190, "allow_custom": True, "min_piece_mm": 50}
        s.execute("set_opening", {"expected_revision": s.revision, "opening": o})
        w.draw_openings()
        assert len(w.opening_widgets) == 4
        with tempfile.TemporaryDirectory() as d:
            s.results_dir = Path(d)/"results"
            started = w.start_analysis("full")
            assert started.get("status") == "running", started
            pump(app, lambda: s.running is None, timeout=600)
            assert s.last_error is None, s.last_error
            r = s.result
            assert not r["fatal"], r["fatal"]
            assert r["l0_pass"], r["report"]
            assert r["l1_state"] == "solved", r["report"]
            assert sum(b["kind"] == "lintel" for b in r["bricks"]) == 1
            print(f"PASS shelter with window: {len(r['bricks'])} elements, L0 pass, L1 {r['l1_state']} "
                  f"({'pass' if r['l1_pass'] else 'not passed'}), {r['time']:.0f} s", flush=True)

        # Open surface…: replaces the design, undoable
        source = _project_root()/"Reference Surface_1.3dm"
        assert w.load_surface(str(source))
        assert w.editor.model.path == source and not closed_u(w.editor.cps)
        w.editor.undo()
        assert closed_u(w.editor.cps)
        print("PASS open a Rhino surface and undo back to the shelter", flush=True)
        print("SHELTER_SMOKE_OK")
    finally:
        w.close()


if __name__ == "__main__":
    main()
