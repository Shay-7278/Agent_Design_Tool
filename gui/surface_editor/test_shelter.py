"""Closed shelter walls: cone surface, seam weld, and openings round a ring."""
import math
import unittest

import numpy as np

from .model import NurbsModel
from .openings import geometry, resized
from .refit import extract_sections
from .topology import change_grid, closed_u, cone, sample, weld_u
from physics_check.pc.fit import fit_sections
from physics_check.pc.geom2d import rect_gap
from physics_check.pc.openings import OpeningWall
from physics_check.pc.params import resolve_params


def shelter_model(**kwargs):
    m = NurbsModel.flat()
    m._srf = cone(**kwargs)
    return m


def window(**kwargs):
    return dict({"id": "window-1", "center_fraction": .5, "width_mm": 200, "height_mm": 260,
                 "sill_mm": 300, "lintel": True, "bearing_mm": 190, "allow_custom": True,
                 "min_piece_mm": 50}, **kwargs)


def ring_paths(r0=1000., r1=950., n=12, p=None):
    """Course lines of a small cone, as fit_sections makes them."""
    secs = []
    for k in range(n):
        z = 67*k+28.5
        r = r0+(r1-r0)*z/(67*n)
        pts = [(r*math.cos(2*math.pi*i/180), r*math.sin(2*math.pi*i/180)) for i in range(180)]
        secs.append((pts+[pts[0]], True))
    return fit_sections(secs, p or resolve_params({}))[0]


class ShelterSurfaceTests(unittest.TestCase):
    def test_cone_is_closed_and_round(self):
        s = cone(1200, 900, 1500)
        pts = sample(s, 121, 21)
        np.testing.assert_allclose(pts[0], pts[-1], atol=1e-9)
        expected = 1200+(900-1200)*pts[..., 2]/1500
        self.assertLess(np.abs(np.hypot(pts[..., 0], pts[..., 1])-expected).max(), 1.)
        self.assertAlmostEqual(pts[..., 2].min(), 0, places=6)
        self.assertAlmostEqual(pts[..., 2].max(), 1500, places=6)

    def test_grid_changes_keep_the_ring_closed(self):
        s = cone()
        for mode in ("refine", "rebuild"):
            changed, _ = change_grid(s, 16, 8, mode, 5.)
            m = NurbsModel.flat()
            m._srf = changed
            self.assertTrue(closed_u(m.control_points()), mode)

    def test_weld_moves_the_seam_twin(self):
        old = NurbsModel.flat()
        old._srf = cone()
        cps = old.control_points()
        moved = cps.copy()
        moved[0, 2] += [10, -20, 0]
        welded = weld_u(cps, moved)
        np.testing.assert_allclose(welded[-1, 2], cps[0, 2]+[10, -20, 0])
        both = cps.copy()
        both[0, 3] += [10, 0, 0]
        both[-1, 3] += [0, 10, 0]
        np.testing.assert_allclose(weld_u(cps, both)[0, 3], cps[0, 3]+[5, 5, 0])
        flat = NurbsModel.flat().control_points()
        np.testing.assert_array_equal(weld_u(flat, flat+1), flat+1)   # open walls untouched

    def test_sections_of_a_shelter_are_closed_rings(self):
        _, sections = extract_sections(shelter_model(base_radius=800, top_radius=700, height=600), {})
        self.assertTrue(all(s["closed"] for s in sections))

    def test_opening_preview_wraps_across_the_seam(self):
        m = shelter_model()
        o, corners, perimeter = geometry(m, window(center_fraction=.01), {})
        self.assertEqual(len(corners), 4)
        angles = np.degrees(np.arctan2(corners[:, 1], corners[:, 0]))
        # 200 mm centred 1% round a ~7.5 m ring: corners either side of +X
        self.assertTrue(angles.min() < 0 < angles.max() and np.ptp(angles) < 20, angles)
        grown = resized(m, o, 1, corners[1]+[0, 0, 0], {})
        self.assertTrue(0 <= grown["center_fraction"] < 1)


class RingOpeningTests(unittest.TestCase):
    def setUp(self):
        self.p = resolve_params({})
        self.paths = ring_paths(p=self.p)

    def wall(self, **kwargs):
        return OpeningWall(self.paths, 0, self.p, [window(**kwargs)])

    def test_ring_layout_passes_l0_without_repair(self):
        w = self.wall()
        self.assertTrue(w.ring_courses)
        failing = {(b.k, b.i): sorted(w.check(b)) for b in w.bricks() if w.check(b)}
        self.assertFalse(failing)

    def test_no_brick_in_the_opening(self):
        w = self.wall()
        o = w.openings[0]
        for b in w.bricks():
            if w.kinds[b] == "lintel" or not o["bottom_course"] <= b.k < o["head_course"]:
                continue
            path = self.paths[b.k]
            centre = o["center_fraction"]*path.length
            here = w.unwrap(b.k, b.s, centre)
            ss = [w.unwrap(b.k, path.nearest(q)[0], here) for q in w.footprint(b)]
            self.assertTrue(max(ss) <= centre-o["width_mm"]/2+1e-4 or min(ss) >= centre+o["width_mm"]/2-1e-4,
                            (b.k, b.i, min(ss), max(ss)))

    def test_opening_straddling_the_seam(self):
        w = self.wall(center_fraction=.005)
        self.assertFalse([b for b in w.bricks() if w.check(b)])

    def test_full_rings_close_with_real_joints_and_keep_the_bond(self):
        w = self.wall()
        near = []
        for k in sorted(w.ring_courses):
            row = [b for b in w.courses[k] if w.kinds[b] != "lintel"]
            gaps = [rect_gap(w.footprint(b), w.footprint(c)) for i, b in enumerate(row) for c in row[i+1:]]
            self.assertGreaterEqual(min(gaps), self.p["min_head"]-1e-6, k)
            if k == 0:
                continue
            # every joint of the ring, the closing one included, clears the joints below
            below = w.joints_below(k)
            ring = sorted(row, key=lambda b: b.s)   # masonry only
            ends = [(b.s+b.length/2+c.s-c.length/2)/2 for b, c in zip(ring, ring[1:])]
            ends.append((ring[-1].s+ring[-1].length/2+ring[0].s+self.paths[k].length-ring[0].length/2)/2)
            L = self.paths[k].length
            for j in ends:
                d = min(abs((j-t+L/2) % L-L/2) for t in below)
                self.assertGreater(d, self.p["brickL"]/8, (k, j))   # never a straight joint
                near.append(d < self.p["brickL"]/4)
        # the bond is kept round the ring: a rare joint closer than a quarter brick
        self.assertLessEqual(sum(near), .03*len(near))

    def test_lintel_sits_over_both_jambs(self):
        w = self.wall()
        lintel = next(b for b in w.bricks() if w.kinds[b] == "lintel")
        self.assertNotIn("overhang", w.check(lintel))
        self.assertNotIn("lintel_bearing", w.check(lintel))
