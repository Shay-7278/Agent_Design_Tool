"""Tests for openings (pc/opening.py): a doorway head closed by corbelling.

From physics_check/:  python -m unittest test_opening -v
"""

import math
import unittest

from pc.loop import run_check
from pc.params import cantilever_step
from test_close import ring_with_gap


def door_job(door_courses, rings, width, r=1500.0, **params):
    """Vertical cylinder: door_courses open courses with a `width` mm doorway,
    then `rings` closed courses (the door top is the first ring)."""
    secs = [ring_with_gap(width, r) for _ in range(door_courses)]
    full = [[r * math.cos(2 * math.pi * i / 600), r * math.sin(2 * math.pi * i / 600)]
            for i in range(600)]
    secs += [{"points": full, "closed": True} for _ in range(rings)]
    prm = {"density": 1900}
    prm.update(params)
    return {"z_base": 0.0, "params": prm, "sections": secs}


def course_bricks(res, k):
    return [b for b in res["bricks"] if b["course"] == k]


class OpeningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.res = run_check(door_job(12, 3, 900.0), use_cra=False)
        cls.op = cls.res["openings"][0]

    def test_opening_found_with_head(self):
        self.assertEqual(self.op["courses"], [0, 11])
        self.assertEqual(self.op["head"], 12)
        self.assertAlmostEqual(self.op["width"], 900.0, delta=5.0)

    def test_corbel_closes_the_gap_under_the_head(self):
        op = self.op
        self.assertTrue(op["closed"], self.res["report"])
        self.assertLessEqual(op["gap"], self.res["params"]["corbel_gap"] + 1e-6)
        self.assertIsNotNone(op["corbel"])
        self.assertEqual(op["corbel"][1], 11)              # up to the course under the head
        # about ceil((900 - corbel_gap) / (2 c)) courses, c = cantilever_step (85 mm with
        # end_max_cantilever = 0: 5 courses; 47.5 mm: 8); a course may step less than c
        c = cantilever_step(self.res["params"])
        plan = int(math.ceil((900 - self.res["params"]["corbel_gap"]) / (2 * c)))
        self.assertGreaterEqual(op["corbel_courses"], plan)
        self.assertLessEqual(op["corbel_courses"], 11)
        self.assertGreater(min(op["reach"]), 0.5 * (900 - 150) - 20)

    def test_closing_brick_sits_over_the_gap(self):
        closing = [b for b in self.res["bricks"] if b["closing"]]
        self.assertEqual(len(closing), 1)
        self.assertEqual(closing[0]["course"], 12)
        x, y = closing[0]["frame"][0][:2]
        self.assertLess(abs(math.atan2(y, x)) * 1500.0, 30.0)   # the doorway is at angle 0

    def test_corbel_bricks_marked_and_no_course_below_corbel(self):
        corbel = [b for b in self.res["bricks"] if b["corbel"]]
        self.assertTrue(corbel)
        start = self.op["corbel"][0]
        self.assertTrue(all(start <= b["course"] < 12 for b in corbel))

    def test_wall_passes_l0(self):
        self.assertTrue(self.res["l0_pass"], self.res["report"])

    def test_report_line(self):
        self.assertTrue(any(line.startswith("opening under course 12") and "closed at course 12"
                            in line for line in self.res["log"]), self.res["log"])

    def test_corbel_off_keeps_the_count_ring(self):
        res = run_check(door_job(12, 2, 900.0, corbel=False), use_cra=False)
        self.assertFalse(any(b["corbel"] or b["closing"] for b in res["bricks"]))
        self.assertFalse(res["openings"][0]["closed"])


class OtherOpeningTests(unittest.TestCase):
    def test_narrow_door_closes_with_few_corbel_courses(self):
        res = run_check(door_job(14, 1, 250.0), use_cra=False)
        op = res["openings"][0]
        self.assertTrue(op["closed"], res["report"])
        self.assertLessEqual(op["corbel_courses"], 4)
        self.assertTrue(res["l0_pass"], res["report"])

    def test_window_over_rings_closes(self):
        r = 1500.0
        full = [[r * math.cos(2 * math.pi * i / 600), r * math.sin(2 * math.pi * i / 600)]
                for i in range(600)]
        secs = ([{"points": full, "closed": True}] * 3 + [ring_with_gap(700.0, r)] * 9
                + [{"points": full, "closed": True}] * 2)
        res = run_check({"z_base": 0.0, "params": {}, "sections": secs}, use_cra=False)
        op = res["openings"][0]
        self.assertEqual((op["courses"], op["head"]), ([3, 11], 12))
        self.assertTrue(op["closed"], res["report"])
        self.assertGreaterEqual(op["corbel"][0], 4)        # the sill course is laid by count
        self.assertTrue(res["l0_pass"], res["report"])


def _show(res):
    for line in res["log"]:
        if line.startswith(("opening", "ring bond", "bond", "course")):
            print(line)
    for k in range(len(res["bricks_per_course"])):
        row = course_bricks(res, k)
        print(k, len(row), "corbel", sum(b["corbel"] for b in row),
              "fail", sum(1 for b in row if b["l0_fail"]))
    print(res["report"].splitlines()[-1])


if __name__ == "__main__":
    import sys
    if "show" in sys.argv:
        _show(run_check(door_job(12, 3, 900.0), use_cra=False))
    else:
        unittest.main()
