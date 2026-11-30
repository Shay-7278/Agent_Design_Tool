"""Step 2, openings: close a doorway (or window) head by corbelling.

An opening is a run of open courses (each cut as one C-shaped piece whose
two ends are the jambs) under a closed course, the head ring.  The opening
closes exactly at the head ring, the drawn door top; below it the jamb ends
step into the opening, course by course, until the gap is narrow enough for
one brick of the head ring to span it:

* find_openings (5): each run of open courses, its head (first closed
  course above, or None when the run reaches the top), and each course's
  jamb gap: the length of a smooth curve across the opening (close.bridge,
  tangent to the course at both jambs) and the straight distance.
* corbel plan: a corbel course may step each jamb end at most
  c = end_max_cantilever past the course below, so a gap G needs about
  n = ceil((G - corbel_gap) / (2 c)) corbel courses, the last one right
  under the head; corbel_gap = (1 - min_contact) * brickL is the widest
  gap the closing brick can span with (L - gap) >= min_contact * L of
  bearing.  l0.settle_counts lays the courses from head - n up and, while
  the gap under the head is still too wide (the end pieces come in fixed
  lengths, so a course can step less than c), starts one course lower.
* extend_paths: every open course of a run with a head, except its first
  course (it has no open course below to corbel from), gets its line
  extended into the opening along the bridge curve, so corbel pieces follow
  the curve the head ring takes over the opening instead of a straight
  tangent.  wall.edges keeps where the surface edges are on the extended
  line; the regular end fill still stops at them.
* the corbel end fill itself is wall.place_bond (corbel mode, 6), the
  closing brick wall.place_ring_bond over the open course (7), and the
  report opening_report (8).
"""

from __future__ import division

import math

from .close import bridge

AIM_MARGIN = 10.0   # corbel ends aim this much inside corbel_gap [mm]


def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _plen(pts):
    return sum(_dist(a, b) for a, b in zip(pts, pts[1:]))


def _walk(pts, dist):
    """Points of the polyline from pts[0] up to arc length dist (the last
    one interpolated)."""
    out, run = [pts[0]], 0.0
    for a, b in zip(pts, pts[1:]):
        d = _dist(a, b)
        if run + d >= dist:
            t = (dist - run) / d if d > 1e-12 else 0.0
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            return out
        out.append(b)
        run += d
    return out


def jamb_curve(path, p):
    """[end of the course, bridge points..., start of the course]: the
    smooth curve across the opening of open course line path."""
    pts = path.pts
    return [pts[-1]] + bridge(pts, pts, 0.5 * p["brickL"]) + [pts[0]]


def aim_gap(p):
    return max(0.0, p["corbel_gap"] - AIM_MARGIN)


def find_openings(paths, p):
    """Runs of open courses: [{"first", "last", "head" (closed course above
    or None), "gaps": {course: (curve length, straight distance) of its jamb
    gap [mm]}, "width", "chord" (of the course under the head), "plan_n"
    (corbel courses estimated from the width)}]."""
    out = []
    n, k = len(paths), 0
    c = p["end_max_cantilever"] if p["end_max_cantilever"] > 0 else 0.25 * p["brickL"]
    while k < n:
        if paths[k].closed:
            k += 1
            continue
        first = k
        while k < n and not paths[k].closed:
            k += 1
        o = {"first": first, "last": k - 1, "head": k if k < n else None, "gaps": {}}
        for j in range(first, k):
            pts = paths[j].pts
            o["gaps"][j] = (_plen(jamb_curve(paths[j], p)), _dist(pts[0], pts[-1]))
        o["width"], o["chord"] = o["gaps"][k - 1]
        o["plan_n"] = int(math.ceil(max(0.0, o["width"] - p["corbel_gap"]) / (2.0 * c) - 1e-9))
        out.append(o)
    return out


def corbel_courses(o):
    """Courses that may corbel: the run except its first course."""
    return range(o["first"] + 1, o["last"] + 1) if o["head"] is not None else range(0)


def extend_paths(paths, openings, p):
    """(paths, edges, reach): the lines of the corbel-capable courses
    extended into their openings along the jamb curve (each end by half the
    curve less brickL / 4, so the two extensions do not meet); edges[k] =
    (s, s) of the surface edges on course k's line ((0, length) unless
    extended); reach[k] = how far each corbel end may go past its edge
    [mm], so the gap left is aim_gap(p) (a gap already narrower: one
    end_max_cantilever step, keeping at least head_joint open)."""
    from .geom2d import Path2
    out = list(paths)
    edges = [(0.0, pa.length) for pa in paths]
    reach = {}
    c = p["end_max_cantilever"] if p["end_max_cantilever"] > 0 else 0.25 * p["brickL"]
    for o in openings:
        for k in corbel_courses(o):
            path = paths[k]
            curve = jamb_curve(path, p)
            ext = max(0.0, 0.5 * _plen(curve) - 0.25 * p["brickL"])
            if ext < 1.0:
                continue
            tail = _walk(curve, ext)                  # from the end into the opening
            head = _walk(curve[::-1], ext)            # from the start into the opening
            pts = head[::-1][:-1] + list(path.pts) + tail[1:]
            e0 = _plen(head)
            out[k] = Path2(pts, False)
            edges[k] = (e0, e0 + path.length)
            g = o["gaps"][k][0]
            # down to aim_gap; on a gap already narrower, still one cantilever
            # step (the regular end fill can stop short of the edge), leaving
            # at least a head joint
            reach[k] = max(0.0, 0.5 * (g - aim_gap(p)), min(c, 0.5 * (g - p["head_joint"])))
    return out, edges, reach


def opening_report(wall, openings):
    """(log lines, [per opening dict]) after l0.settle_counts."""
    p = wall.p
    lines, out = [], []
    for o in openings:
        if o["head"] is None:
            continue
        h = o["head"]
        d = {"courses": [o["first"], o["last"]], "head": h, "width": o["width"],
             "chord": o["chord"], "z_head": wall.z_base + h * wall.pitch,
             "corbel": None, "corbel_courses": 0, "gap": o.get("gap"),
             "closed": bool(o.get("closed")), "reach": [0.0, 0.0], "drop": 0.0}
        start = o.get("start", h)
        if not p["corbel"]:
            lines.append("opening under course {} (courses {}-{}): jamb gap {:.0f} mm; corbel off, "
                         "the head ring is laid by count over the gap".format(
                             h, o["first"], o["last"], o["width"]))
            out.append(d)
            continue
        reach = [0.0, 0.0]
        for k in range(start, h):
            row = sorted(wall.courses[k], key=lambda b: b.s)
            if not row:
                continue
            e0, e1 = wall.edges[k]
            reach[0] = max(reach[0], e0 - (row[0].s - 0.5 * row[0].length))
            reach[1] = max(reach[1], (row[-1].s + 0.5 * row[-1].length) - e1)
        d.update({"corbel": [start, h - 1] if start < h else None, "corbel_courses": h - start,
                  "reach": reach, "drop": (h - start) * wall.pitch,
                  "z_corbel": wall.z_base + start * wall.pitch})
        g = o.get("gap")
        txt = ("opening under course {} (courses {}-{}, door top z = {:.0f} mm): jamb gap {:.0f} mm "
               "(straight {:.0f}); ".format(h, o["first"], o["last"], d["z_head"], o["width"],
                                            o["chord"]))
        if start < h:
            txt += ("corbelled over {} course(s) from course {} ({:.0f} mm below the door top), "
                    "ends past the surface edge up to {:.0f}/{:.0f} mm (start/end); ".format(
                        h - start, start, d["drop"], reach[0], reach[1]))
        else:
            txt += "no corbel needed; "
        if o.get("closed"):
            txt += "closed at course {} by one brick over a {:.0f} mm gap ({:.0f} mm bearing)".format(
                h, g, wall.L - g)
        else:
            txt += ("NOT closed: {:.0f} mm gap left under course {} (corbel_gap {:.0f} mm); the head "
                    "ring is laid by count over it".format(g if g is not None else o["width"], h,
                                                          p["corbel_gap"]))
        lines.append(txt)
        out.append(d)
    return lines, out
