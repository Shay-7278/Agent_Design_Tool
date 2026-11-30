"""Step 2-4 helpers: head-joint redistribution and course settling (fit), and
the smallest single-brick move that passes L0 (used by the clean-up after
the QP repair in l0qp.py).  The L0 repair itself is l0qp.l0_repair_qp."""

from __future__ import division

import math

from .geom2d import rect_gap
from .params import move_cap

DIRS16 = [(math.cos(2 * math.pi * j / 16.0), math.sin(2 * math.pi * j / 16.0)) for j in range(16)]
DIRS_LATERAL = [(0.0, 1.0), (0.0, -1.0)]


def smallest_move(wall, b, dirs, ok):
    """Smallest (distance, s, u) along any of dirs (ds, du per mm) where ok(s, u)."""
    p = wall.p
    step, max_move = p["move_step"], move_cap(p)
    best = None
    for ds, du in dirs:
        prev, d, found = 0.0, step, None
        while d <= max_move + 1e-9:
            if best is not None and d >= best[0]:
                break
            if ok(b.s + ds * d, b.u + du * d):
                found = d
                break
            prev, d = d, d + step
        if found is None:
            continue
        lo, hi = prev, found
        for _ in range(8):
            mid = 0.5 * (lo + hi)
            if ok(b.s + ds * mid, b.u + du * mid):
                hi = mid
            else:
                lo = mid
        if best is None or hi < best[0]:
            best = (hi, b.s + ds * hi, b.u + du * hi)
    return best


def _course_order(wall, k):
    return sorted(wall.courses[k], key=lambda b: b.s)


def repair_spacing(wall, k):
    """Push colliding bricks of course k apart along the course, taking the
    space from the other head joints.  Returns None or an error message."""
    p = wall.p
    path = wall.paths[k]
    closed = path.closed
    for _it in range(60):
        bs = _course_order(wall, k)
        n = len(bs)
        nj = n if closed else n - 1
        fps = [wall.footprint(b) for b in bs]
        viol = []
        for i in range(n):
            for j in range(i + 1, n):
                g = rect_gap(fps[i], fps[j])
                if g < p["min_head"] - 1e-6:
                    viol.append((i, j, p["min_head"] - g))
        if not viol:
            break
        adj = [rect_gap(fps[q], fps[(q + 1) % n]) for q in range(nj)]
        add = [0.0] * nj
        for i, j, d in viol:
            joints = list(range(i, j))
            if closed and (j - i) > n / 2.0:
                joints = list(range(j, n)) + list(range(0, i))
            per = (d + 0.25) / len(joints)
            for q in joints:
                add[q] = max(add[q], per)
        need = sum(add)
        slack = [0.0 if add[q] > 0 else max(0.0, adj[q] - p["min_head"]) for q in range(nj)]
        total = sum(slack)
        if total < need:
            return ("course {}: cannot keep every head joint >= min_head ({:.0f} mm) with "
                    "its {} bricks".format(k, p["min_head"], n))
        for q in range(nj):
            add[q] -= need * slack[q] / total
        e = [bs[q + 1].s - bs[q].s if q < n - 1 else bs[0].s + path.length - bs[q].s
             for q in range(nj)]
        new_s = [bs[0].s]
        for q in range(n - 1):
            new_s.append(new_s[-1] + e[q] + add[q])
        if not closed:
            shift = (sum(b.s for b in bs) - sum(new_s)) / n
            new_s = [s + shift for s in new_s]
        for b, s in zip(bs, new_s):
            if abs(s - b.s) > 1e-9:
                wall.move(b, s, b.u)
    else:
        return "course {}: head-joint redistribution did not converge".format(k)
    bs = _course_order(wall, k)
    n = len(bs)
    nj = n if closed else n - 1
    for q in range(nj):
        g = rect_gap(wall.footprint(bs[q]), wall.footprint(bs[(q + 1) % n]))
        if g > p["max_head"] + 1e-6 and not wall.widened[k]:
            return ("course {}: head joint {:.1f} mm exceeds max_head {:.0f} mm after "
                    "redistribution".format(k, g, p["max_head"]))
    return None


def _settle_course(wall, k, course_log):
    """Lay and settle course k (see settle_counts); its log lines replace
    course_log[k]."""
    log = course_log[k] = []
    n = wall.counts[k]     # middle-brick count on an open course, total on a closed one
    b0 = len(wall.courses[k])
    both_open = k > 0 and not wall.paths[k].closed and not wall.paths[k - 1].closed
    ring = k > 0 and wall.paths[k].closed and (wall.paths[k - 1].closed or k in wall.ring_gap)
    if (both_open and wall.place_bond(k)) or (ring and wall.place_ring_bond(k)):
        # running bond: bricks stay over the joints below; a curve that
        # makes them collide only shifts joints (no brick is dropped)
        if wall.course_collides(k):
            err = repair_spacing(wall, k)
            if err:
                log.append(err + " (bond layout: left to the L0 repair)")
        for b in wall.courses[k]:
            b.s0, b.u0, b.status = b.s, b.u, "passed"
            b.st, b.ut, b.r0, b.rt = b.s, b.u, b.r, b.r
        return
    while wall.course_collides(k) and repair_spacing(wall, k) and n > 1:
        n -= 1
        wall.place_course(k, n, widen=True)
    for b in wall.courses[k]:
        b.s0, b.u0, b.status = b.s, b.u, "passed"
        b.st, b.ut, b.r0, b.rt = b.s, b.u, b.r, b.r
    if len(wall.courses[k]) != b0:
        msg = "course {}: {} -> {} bricks (curvature: head joints < min_head)".format(
            k, b0, len(wall.courses[k]))
        if wall.widened[k]:
            msg += "; head joints widened to {:.1f} mm (> max_head {:.0f} mm)".format(
                wall.head_joint(k), wall.p["max_head"])
        log.append(msg)


def settle_counts(wall, log, openings=()):
    """Part of the fit (step 2): make every course collision-free before the
    checks.  An open course above an open course is laid over the joints
    below (wall.place_bond), and so is a ring above a ring
    (wall.place_ring_bond).  Other courses (course 0, a ring over an open
    course or the other way round, or a course with no joint below on its
    line) keep the count from fit.py.
    Chord bricks on a curve lose head joint on the concave side, so a
    colliding course first has its head joints redistributed within
    [min_head, max_head].  If that fails, a bond course is left to the L0
    repair; a count course drops a brick and is re-spaced over its full
    length, so its ends stay in line with the courses above and below (its
    head joints may then exceed max_head; reported).  The settled positions
    are the fitted reference.

    Openings (opening.py, with corbel on): the courses from head - plan_n
    up to under an opening's head ring are laid with corbel ends
    (wall.place_bond).  On reaching the head, while the gap left under it
    is wider than corbel_gap and a lower course can still corbel, the
    corbel starts one course lower and those courses are laid again.  If
    the gap is then at most corbel_gap, the head ring is bonded over the
    course below with the gap as a joint (wall.place_ring_bond), else it is
    laid by count as before.  Sets o["start"], o["gap"], o["closed"]."""
    p = wall.p
    openings = [o for o in openings if o["head"] is not None] if p["corbel"] else []
    course_log = [[] for _ in wall.courses]

    def corbel_from(o, start):
        o["start"] = start
        for j in range(o["first"] + 1, o["head"]):
            (wall.corbel.add if j >= start else wall.corbel.discard)(j)

    for o in openings:
        corbel_from(o, max(o["first"] + 1, o["head"] - o["plan_n"]))
    heads = dict((o["head"], o) for o in openings)
    for k in range(len(wall.courses)):
        o = heads.get(k)
        if o is not None:
            gap = wall.opening_gap(k - 1)
            while gap > p["corbel_gap"] + 1e-6 and o["start"] > o["first"] + 1:
                corbel_from(o, o["start"] - 1)
                for j in range(o["start"], k):
                    _settle_course(wall, j, course_log)
                gap = wall.opening_gap(k - 1)
            o["gap"] = gap
            o["closed"] = gap <= p["corbel_gap"] + 1e-6
            if o["closed"]:
                wall.ring_gap.add(k)
        _settle_course(wall, k, course_log)
    for lines in course_log:
        log.extend(lines)
    if wall.ring_change:
        ch = [(k, c) for k, c in sorted(wall.ring_change.items()) if c]
        log.append("ring bond: {} ring(s) laid over the joints of the ring below; bricks "
                   "inserted/removed to keep head joints near head_joint: {}".format(
                       len(wall.ring_change),
                       ", ".join("course {} {:+d}".format(k, c) for k, c in ch) if ch else "none"))
    if wall.end_dev:
        devs =[(d, k, e) for k, ds in wall.end_dev.items() for e, d in zip(("start", "end"), ds)]
        gap, kg, eg = max(devs)
        hang, kh, eh = min(devs)
        log.append("bond layout: {} course(s) laid over the joints below (end bricks not clipped); "
                   "largest open end gap {:.0f} mm (course {} {}), largest overhang past the "
                   "surface edge {:.0f} mm (course {} {})".format(
                       len(wall.end_dev), max(gap, 0.0), kg, eg, max(-hang, 0.0), kh, eh))
        ch = [(k, c) for k, c in sorted(wall.bond_change.items()) if c]
        log.append("bond layout: middle bricks inserted/removed to keep head joints near head_joint: "
                   + (", ".join("course {} {:+d}".format(k, c) for k, c in ch) if ch else "none"))
        log.append("bond end gaps/overhangs per course [mm, + = gap, - = past edge]: " + ", ".join(
            "{}: {:+.0f}/{:+.0f}".format(k, *wall.end_dev[k]) for k in sorted(wall.end_dev)))
        if wall.end_cut:
            log.append("bond layout: end fill cut back where the course below stops short "
                       "(end_support; pieces left out start/end, 0.5 = full brick -> half bat): "
                       + ", ".join("course {} {:g}/{:g}".format(k, *wall.end_cut[k])
                                   for k in sorted(wall.end_cut)))
