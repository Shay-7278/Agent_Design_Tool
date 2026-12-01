"""Opening geometry, placement, lintel and persistence regression tests."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from .model import NurbsModel
from .openings import geometry, validate_openings
from .session import clone_model, surface_hash
from physics_check.pc.openings import OpeningWall, fit_interval, run_opening_check
from physics_check.pc.geom2d import Path2
from physics_check.pc.params import resolve_params


def window(**kwargs):
    return dict({"id": "window-1", "center_fraction": .5, "width_mm": 900, "height_mm": 600,
                 "sill_mm": 500, "lintel": True, "bearing_mm": 190, "allow_custom": True,
                 "min_piece_mm": 50}, **kwargs)


def job(opening=None):
    return {"z_base": 0, "params": {}, "sections": [{"points": [[0, 0], [3000, 0]], "closed": False} for _ in range(22)],
            "openings": [window() if opening is None else opening]}


class OpeningTests(unittest.TestCase):
    def test_curved_opening_regression_generates_without_intrusion(self):
        fixture = Path(__file__).with_name("fixtures") / "curved_opening_job.json"
        r = run_opening_check(json.loads(fixture.read_text()), False)
        self.assertIsNone(r["fatal"])
        self.assertTrue(r["l0_pass"])
        self.assertEqual(len(r["bricks"]), 325)
        # jamb closers are sized for the curve when laid, so the boundary fit
        # has nothing left to shorten
        self.assertEqual(len(r["boundary_adjustments"]), 0)
        self.assertFalse(any("opening_boundary" in b["l0_fail"] for b in r["bricks"]))
        self.assertTrue(all(b["length"] >= 50 for b in r["bricks"] if b["kind"] == "custom"))

    def test_bad_inputs_and_multiple_openings_rejected(self):
        for value in ([window(), window(id="two")], [window(width_mm=float("nan"))], [window(lintel="yes")], [window(center_fraction=2)]):
            with self.subTest(value=value), self.assertRaises(ValueError): validate_openings(value)

    def test_preview_snaps_courses_without_editing_surface(self):
        m = NurbsModel.flat()
        before = m.control_points().copy()
        o, corners, perimeter = geometry(m, window(), {})
        self.assertEqual(o["effective_sill_mm"], 469)
        self.assertEqual(o["effective_head_mm"], 1139)
        self.assertEqual(corners.shape, (4, 3))
        self.assertGreater(len(perimeter), 20)
        np.testing.assert_array_equal(before, m.control_points())

    def test_tall_opening_fails_until_wall_tall_enough(self):
        with self.assertRaisesRegex(ValueError, "at least"):
            geometry(NurbsModel.flat(), window(height_mm=1200, sill_mm=800), {})
        geometry(NurbsModel.flat(height=2500), window(height_mm=1200, sill_mm=800), {})

    def test_full_and_half_preferred_over_custom(self):
        p = resolve_params({})
        pieces, gap = fit_interval(0, 600, 0, p)
        self.assertEqual([ln for _, ln in pieces], [190]*3)
        self.assertEqual(gap, 15)

    def opening_wall(self, name=None):
        if name is None:
            j = job()
        else:
            j = json.loads((Path(__file__).with_name("fixtures") / name).read_text())
        from physics_check.pc.fit import fit_sections
        p = resolve_params(j.get("params", {}))
        paths = fit_sections([(s["points"], s.get("closed", False)) for s in j["sections"]], p)[0]
        return OpeningWall(paths, 0., p, j["openings"]), p

    def test_cut_pieces_only_at_the_jambs(self):
        # whole and half bricks at the free wall ends; a cut piece only
        # against the opening, or next to the one there
        for name in (None, "curved_opening_job.json", "wavy_window_job.json"):
            w, p = self.opening_wall(name)
            for k, row in enumerate(w.courses):
                row = sorted([b for b in row if w.kinds[b] != "lintel"], key=lambda b: b.s)
                length = w.paths[k].length
                for i, b in enumerate(row):
                    _, lo, hi = w.regions[b]
                    region = [c for c in row if w.regions[c][0] == w.regions[b][0]]
                    j = region.index(b)
                    at_wall_end = (j == 0 and lo <= 1e-6) or (j == len(region)-1 and hi >= length-1e-6)
                    with self.subTest(fixture=name, course=k, piece=i):
                        if at_wall_end:
                            self.assertIn(w.kinds[b], ("full", "half"))
                        if w.kinds[b] == "custom":
                            near_jamb = (lo > 1e-6 and j <= 1) or (hi < length-1e-6 and j >= len(region)-2)
                            self.assertTrue(near_jamb, (lo, hi, j, len(region)))

    def test_one_cut_piece_per_jamb_and_closed_wall_ends(self):
        # the 2026-11-29 GUI run (window_ends_job.json): the bond bricks next
        # to a course end may sit up to bond_shift off their joint, so jambs
        # close with whole or half bricks where they can and never with two
        # cut pieces side by side; free wall ends get their half brick
        # instead of a ~100 mm hole, and the head course over the lintel
        # stays bonded (no stacked joints)
        for name in ("curved_opening_job.json", "window_ends_job.json"):
            w, p = self.opening_wall(name)
            cuts, open_ends, stacked = 0, 0, 0
            for k, row in enumerate(w.courses):
                row = sorted([b for b in row if w.kinds[b] != "lintel"], key=lambda b: b.s)
                cuts += sum(w.kinds[b] == "custom" for b in row)
                for a, b in zip(row, row[1:]):
                    if w.regions[a][0] != w.regions[b][0]: continue
                    with self.subTest(fixture=name, course=k, piece=a.i):
                        self.assertFalse(w.kinds[a] == w.kinds[b] == "custom")
                    if k:
                        jt = (a.s+a.length/2+b.s-b.length/2)/2
                        stacked += min(abs(jt-t) for t in w.joints_below(k)) < p["brickL"]/4
                length = w.paths[k].length
                open_ends += (row[0].s-row[0].length/2 > 25) + (length-row[-1].s-row[-1].length/2 > 25)
            self.assertEqual(len(w.boundary_adjustments), 0, name)
            self.assertEqual(stacked, 0, name)
            self.assertLessEqual(open_ends, 1, name)
            self.assertLessEqual(cuts, 8, name)

    def test_bond_shift_zero_keeps_bricks_on_their_joints(self):
        w, p = self.opening_wall()
        self.assertEqual(p["bond_shift"], 25.)
        self.assertEqual(len(w._shifts(1.)), 51)
        w.p = dict(p, bond_shift=0.)
        self.assertEqual(w._shifts(1.), [0.])

    def test_wavy_window_wall_keeps_the_bond(self):
        # the GUI run that showed stacked joints under the opening: courses
        # are bonded to the course below (a rare joint closer than a quarter
        # brick on the tight curves at the jambs) and only a couple of bricks
        # need the L0 repair
        w, p = self.opening_wall("wavy_window_job.json")
        near, total = 0, 0
        for k in range(1, len(w.paths)):
            below = w.joints_below(k)
            row = sorted([b for b in w.courses[k] if w.kinds[b] != "lintel"], key=lambda b: b.s)
            for a, b in zip(row, row[1:]):
                if w.regions[a][0] != w.regions[b][0]: continue
                jt = (a.s+a.length/2+b.s-b.length/2)/2
                total += 1
                near += min(abs(jt-t) for t in below) < p["brickL"]/4
        self.assertLessEqual(near, 3, (near, total))
        self.assertLessEqual(sum(bool(w.check(b)) for b in w.bricks()), 3)

    def test_curved_lintel_carries_the_bricks_above(self):
        # the plate follows the curved course: no brick over it overhangs,
        # and it bears on both jambs
        for name in ("curved_opening_job.json", "wavy_window_job.json"):
            w, p = self.opening_wall(name)
            lintel = next(b for b in w.bricks() if w.kinds[b] == "lintel")
            self.assertFalse(w.check(lintel), name)
            above = [b for b in w.courses[lintel.k] if b is not lintel and lintel in w.support_candidates(b)]
            self.assertTrue(above)
            for b in above:
                with self.subTest(fixture=name, brick=b.i):
                    self.assertNotIn("overhang", w.check(b))
                    self.assertNotIn("contact", w.check(b))

    def test_curved_opening_courses_keep_running_bond(self):
        fixture = Path(__file__).with_name("fixtures") / "curved_opening_job.json"
        j = json.loads(fixture.read_text())
        from physics_check.pc.fit import fit_sections
        p = resolve_params(j.get("params", {}))
        paths = fit_sections([(s["points"], s.get("closed", False)) for s in j["sections"]], p)[0]
        wall = OpeningWall(paths, 0., p, j["openings"])
        for k in range(1, len(paths)):
            below = wall.joints_below(k)      # course k-1 joints, on course k
            row = sorted([b for b in wall.courses[k] if wall.kinds[b] != "lintel"], key=lambda b: b.s)
            joints = [(a.s+a.length/2+b.s-b.length/2)/2 for a, b in zip(row, row[1:])
                      if wall.regions[a][0] == wall.regions[b][0]]
            for jt in joints:
                with self.subTest(course=k, joint=round(jt)):
                    self.assertGreaterEqual(min(abs(jt-t) for t in below), p["brickL"]/4-1)

    def test_custom_only_at_interval_ends_and_minimum_enforced(self):
        p = resolve_params({})
        pieces, gap = fit_interval(0, 280, 0, p, True, 50)
        self.assertAlmostEqual(pieces[0][0]-pieces[0][1]/2, 0)
        self.assertAlmostEqual(pieces[-1][0]+pieces[-1][1]/2, 280)
        self.assertTrue(all(50 <= ln <= 190 for _, ln in pieces))
        with self.assertRaises(ValueError): fit_interval(0, 280, 0, p, False, 50)

    def test_no_brick_in_opening_and_lintel_is_not_grounded(self):
        p = resolve_params({})
        w = OpeningWall([Path2([[0, 0], [3000, 0]], False) for _ in range(22)], 0, p, [window()])
        for b in w.bricks():
            if 7 <= b.k < 17:
                self.assertTrue(b.s+b.length/2 <= 1050+1e-6 or b.s-b.length/2 >= 1950-1e-6)
            self.assertFalse(w.check(b), (b.k, b.i, w.check(b)))
        lintels = [b for b in w.bricks() if w.kinds[b] == "lintel"]
        self.assertEqual(len(lintels), 1)
        lintel = lintels[0]
        self.assertGreater(lintel.k, 0)
        contacts = w.supports(lintel)
        self.assertTrue(any(c.s < 1050 for c, _, _ in contacts))
        self.assertTrue(any(c.s > 1950 for c, _, _ in contacts))

    def test_no_lintel_reports_unsupported_masonry(self):
        w = OpeningWall([Path2([[0, 0], [3000, 0]], False) for _ in range(22)], 0,
                        resolve_params({}), [window(lintel=False)])
        self.assertTrue(any("contact" in w.check(b) for b in w.bricks()))

    def test_concealed_lintel_preserves_all_head_course_masonry(self):
        with_lintel = run_opening_check(job(), False)
        # Compare placement before repair: unsupported no-lintel masonry may
        # subsequently move during optimization, which is now intentional.
        with patch("physics_check.pc.l0qp.l0_repair_qp", return_value=(False, None)):
            without = run_opening_check(job(window(lintel=False)), False)
        def masonry(r):
            return [(b["course"], b["length"], b["frame"]) for b in r["bricks"] if b["kind"] != "lintel"]
        self.assertEqual(masonry(with_lintel), masonry(without))
        from .wall_view import build_wall_meshes
        visible = dict(with_lintel, bricks=[b for b in with_lintel["bricks"] if not b["hidden"]])
        self.assertEqual(sum(m.n_cells for _, m in build_wall_meshes(with_lintel)),
                         sum(m.n_cells for _, m in build_wall_meshes(visible)))

    def test_concealed_support_transfers_load_to_both_jambs(self):
        j = job(); j["params"]["stage_check"] = False
        r = run_opening_check(j, True)
        self.assertIsNone(r["fatal"])
        self.assertTrue(r["ok"])
        self.assertEqual(r["equilibrium_method"], "rbe_explicit_opening_contacts")
        lintel = next(b for b in r["bricks"] if b["kind"] == "lintel")
        key = [lintel["course"], lintel["index"]]
        bearings = [i for i in r["interfaces"] if i["upper"] == key and i["P"] > 0]
        self.assertTrue(any(i["centroid"][0] < 1050 for i in bearings))
        self.assertTrue(any(i["centroid"][0] > 1950 for i in bearings))
        self.assertTrue(any(i["lower"] == key and i["P"] > 0 for i in r["interfaces"]))

    def test_result_contains_cut_schedule_and_assumptions(self):
        r = run_opening_check(job(), False)
        self.assertTrue(r["l0_pass"], r.get("fatal"))
        self.assertFalse(r["ok"])
        self.assertEqual(r["l1_state"], "skipped")
        self.assertIn("custom_piece_schedule", r)
        self.assertIn("capacity", r["opening_assumptions"].lower())

    def test_persistence_snapshot_and_freshness_hash(self):
        m = NurbsModel.flat()
        before = m.control_points().copy()
        old_hash = surface_hash(m)
        m.openings = [window()]
        self.assertNotEqual(old_hash, surface_hash(m))
        snap = clone_model(m)
        m.openings[0]["width_mm"] = 800
        self.assertEqual(snap.openings[0]["width_mm"], 900)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/"window.3dm"
            m.save(p)
            loaded = NurbsModel.load(p)
            self.assertEqual(loaded.openings, m.openings)
            np.testing.assert_array_equal(loaded.control_points(), before)


if __name__ == "__main__": unittest.main()
