"""Tests for pc/close.py (joining / closing section pieces) and its use in run_check.

From physics_check/:  python -m unittest test_close -v
"""

import math
import unittest

from pc.close import close_sections
from pc.geom2d import Path2
from pc.loop import run_check
from pc.params import resolve_params

R = 2000.0


def arc(a0, a1, r=R, step=20.0):
    """Points on a circle of radius r from angle a0 to a1 [rad], about step mm apart."""
    n = max(2, int(abs(a1 - a0) * r / step) + 1)
    return [[r * math.cos(a0 + (a1 - a0) * i / (n - 1)),
             r * math.sin(a0 + (a1 - a0) * i / (n - 1))] for i in range(n)]


def ring_with_gap(gap, r=R):
    """Open section: a full circle missing an arc of about `gap` mm at angle 0."""
    h = 0.5 * gap / r
    return {"points": arc(h, 2 * math.pi - h, r), "closed": False}


def close(sections, close_gap):
    return close_sections(sections, resolve_params({"close_gap": close_gap}))


class CloseSectionsTests(unittest.TestCase):
    def test_off_keeps_longest_piece_as_cut(self):
        a, b = arc(0.0, 2.0), arc(3.0, 3.5)
        (sec,), (info,), log = close([{"pieces": [{"points": b}, {"points": a}]}], 0)
        self.assertEqual([list(p) for p in sec[0]], [[float(x), float(y)] for x, y in a])
        self.assertFalse(sec[1])
        self.assertEqual(info["pieces"], 2)
        self.assertEqual(len(info["left_out"]), 1)
        self.assertTrue(any("set close_gap" in line for line in log))

    def test_plain_format_unchanged_when_off(self):
        s = ring_with_gap(100)
        (sec,), (info,), log = close([s], 0)
        self.assertFalse(sec[1])
        self.assertEqual(len(sec[0]), len(s["points"]))
        self.assertEqual(info["bridges"], [])
        self.assertEqual(log, [])

    def test_seam_gap_is_closed_with_a_smooth_bridge(self):
        (sec,), (info,), log = close([ring_with_gap(100)], 150)
        pts, closed = sec
        self.assertTrue(closed)
        self.assertEqual(len(info["bridges"]), 1)
        self.assertAlmostEqual(info["bridges"][0]["gap"], 100.0, delta=0.5)
        self.assertAlmostEqual(Path2(pts, True).length, 2 * math.pi * R, delta=1.0)
        # the bridge follows the circle instead of cutting a chord across it
        self.assertLess(max(abs(math.hypot(x, y) - R) for x, y in pts), 0.1)
        self.assertTrue(any("joined across gaps" in line for line in log))

    def test_pieces_joined_in_any_direction_and_closed(self):
        g = 80.0 / R
        top = arc(g / 2, math.pi - g / 2)
        bottom = arc(2 * math.pi - g / 2, math.pi + g / 2)      # runs the other way
        (sec,), (info,), _log = close([{"pieces": [{"points": top}, {"points": bottom}]}], 150)
        self.assertTrue(sec[1])
        self.assertEqual(len(info["bridges"]), 2)
        self.assertEqual(info["left_out"], [])
        self.assertAlmostEqual(Path2(sec[0], True).length, 2 * math.pi * R, delta=1.0)

    def test_doorway_wider_than_close_gap_stays_open(self):
        secs = [ring_with_gap(900), {"points": arc(0, 2 * math.pi)[:-1], "closed": True}]
        out, info, log = close(secs, 300)
        self.assertFalse(out[0][1])
        self.assertTrue(out[1][1])
        chord = 2 * R * math.sin(0.5 * 900.0 / R)            # 900 mm of arc, ~892 mm straight
        self.assertAlmostEqual(info[0]["end_gap"], chord, delta=0.5)
        self.assertTrue(any("open course(s)" in line and "0: 892" in line for line in log))

    def test_short_piece_is_not_folded_into_a_ring(self):
        u = [[0, 0], [0, 100], [100, 100], [100, 0]]       # 300 mm long, ends 100 mm apart
        (sec,), _info, _log = close([{"points": u}], 150)
        self.assertFalse(sec[1])

    def test_spans_wrap_the_start_of_a_ring(self):
        (sec,), (info,), _log = close([ring_with_gap(100)], 150)
        s0, s1 = info["bridges"][0]["s"]
        length = Path2(sec[0], True).length
        self.assertGreater(s1, length - 1e-6)               # wraps past the start
        self.assertAlmostEqual(s1 - s0, 100.0, delta=1.0)


def cylinder_job(n_courses, gap, close_gap, r=1500.0, door=None):
    """Vertical cylinder; every course has a seam gap of `gap` mm.  door =
    (courses, width): those courses get a gap of `width` instead."""
    secs = []
    for k in range(n_courses):
        g = door[1] if door and k < door[0] else gap
        secs.append(ring_with_gap(g, r))
    return {"z_base": 0.0, "params": {"close_gap": close_gap, "density": 1900}, "sections": secs}


class RunCheckTests(unittest.TestCase):
    def test_cylinder_with_seam_gap_closes_and_marks_infill(self):
        res = run_check(cylinder_job(4, 60, 120), use_cra=False)
        self.assertIsNone(res.get("fatal"))
        self.assertTrue(all(s["closed"] for s in res["sections"]))
        per_course = [sum(1 for b in res["bricks"] if b["course"] == k and b["infill"])
                      for k in range(4)]
        self.assertTrue(all(1 <= n <= 2 for n in per_course), per_course)
        self.assertTrue(res["l0_pass"], res["report"])

    def test_close_gap_off_leaves_courses_open(self):
        res = run_check(cylinder_job(4, 60, 0), use_cra=False)
        self.assertTrue(not any(s["closed"] for s in res["sections"]))
        self.assertFalse(any(b["infill"] for b in res["bricks"]))

    def test_rings_above_a_doorway_are_built_closed(self):
        res = run_check(cylinder_job(5, 60, 120, door=(2, 900)), use_cra=False)
        self.assertEqual([s["closed"] for s in res["sections"]], [False, False, True, True, True])
        self.assertTrue(any("closed over an open course" in line and line.endswith(": 2")
                            for line in res["log"]), res["log"])


if __name__ == "__main__":
    unittest.main()
