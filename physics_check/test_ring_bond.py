"""Tests for the ring bond (wall.place_ring_bond): a ring laid over the joints of the ring below.

From physics_check/:  python -m unittest test_ring_bond -v
"""

import math
import unittest

from pc.fit import fit_sections
from pc.geom2d import rect_gap
from pc.l0 import settle_counts
from pc.params import resolve_params
from pc.wall import Wall

P = resolve_params({})


def ring(r, n=400):
    return [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def build(radii, closed=None):
    """Fitted and settled wall on circular sections (all closed unless given)."""
    closed = closed or [True] * len(radii)
    secs = [(ring(r), c) if c else (ring(r)[20:-20], False) for r, c in zip(radii, closed)]
    paths, counts, _j, _info = fit_sections(secs, P)
    wall = Wall(paths, 0.0, P, counts)
    log = []
    settle_counts(wall, log)
    return wall, log


def joint_angles(wall, k):
    """Polar angle of each head joint of ring k (midway between neighbouring brick ends)."""
    row = sorted(wall.courses[k], key=lambda b: b.s)
    out = []
    for a, b in zip(row, row[1:] + row[:1]):
        ax, ay, atx, aty = wall.pose(a)[:4]
        bx, by, btx, bty = wall.pose(b)[:4]
        mx = 0.5 * (ax + atx * 0.5 * a.length + bx - btx * 0.5 * b.length)
        my = 0.5 * (ay + aty * 0.5 * a.length + by - bty * 0.5 * b.length)
        out.append(math.atan2(my, mx))
    return out


def offsets(wall, k, r):
    """Distance [mm, along ring k] from each joint of ring k to the nearest joint of ring k - 1."""
    below = joint_angles(wall, k - 1)
    return [min(abs((a - b + math.pi) % (2 * math.pi) - math.pi) for b in below) * r
            for a in joint_angles(wall, k)]


def footprint_joints(wall, k):
    row = sorted(wall.courses[k], key=lambda b: b.s)
    return [rect_gap(wall.footprint(a), wall.footprint(b)) for a, b in zip(row, row[1:] + row[:1])]


class RingBondTests(unittest.TestCase):
    def test_same_size_rings_are_a_full_running_bond(self):
        wall, _log = build([1500.0] * 4)
        for k in range(1, 4):
            self.assertIn(k, wall.ring_change)
            self.assertEqual(wall.ring_change[k], 0)
            # every joint sits about half a brick from the joints below
            self.assertGreater(min(offsets(wall, k, 1500.0)), 80.0)

    def test_shrinking_rings_keep_the_bond_and_the_joint_range(self):
        radii = [1500.0 - 20.0 * k for k in range(8)]
        wall, log = build(radii)
        removed = sum(-c for c in wall.ring_change.values())
        self.assertGreater(removed, 0)                       # rings shrink: bricks removed
        stacked = total = 0
        for k in range(1, len(radii)):
            d = offsets(wall, k, radii[k])
            stacked += sum(1 for x in d if x < 40.0)
            total += len(d)
            gaps = footprint_joints(wall, k)
            self.assertGreaterEqual(min(gaps), P["min_head"] - 0.05, (k, min(gaps)))
            self.assertLessEqual(max(gaps), P["max_head"] + 0.05, (k, max(gaps)))
        # the evenly spaced rings used before stacked ~25% of the joints here
        self.assertLess(stacked / total, 0.10, (stacked, total))
        self.assertTrue(any(line.startswith("ring bond:") for line in log))

    def test_ring_over_an_open_course_is_not_ring_bonded(self):
        wall, _log = build([1500.0, 1500.0, 1500.0], closed=[False, True, True])
        self.assertNotIn(1, wall.ring_change)               # over the opening: placed by count
        self.assertIn(2, wall.ring_change)                  # ring over a ring: bonded


if __name__ == "__main__":
    unittest.main()
