"""Step 6: move bricks above failing interfaces (top-down), or reduce the
overhang of suspected sliding bricks when the CRA solve does not converge."""

from __future__ import division

import math

from .params import EPS, MM, move_cap


def _toward(wall, b, dir_xy, dist, label):
    """Move b by dist along the plan direction dir_xy, shrinking the step until
    L0 still passes; flag b if even min_step fails.  Returns True if moved.
    Only b is checked: bricks around it that the move breaks are left to the
    QP L0 repair (l0qp.py), which also moves bricks in groups when no single
    move frees one (_group_move).  Checking them here blocks most moves."""
    p = wall.p
    if hasattr(wall, "movable") and not wall.movable(b):
        return False
    _cx, _cy, tx, ty, xx, xy = wall.pose(b)
    ln = math.hypot(*dir_xy)
    if ln < EPS:
        b.flag(label + ": no move direction")
        return False
    dx, dy = dir_xy[0] / ln, dir_xy[1] / ln
    ds, du = dx * tx + dy * ty, dx * xx + dy * xy
    d = min(max(dist, p["min_step"]), move_cap(p))
    while d >= p["min_step"] - 1e-9:
        s, u = b.s + ds * d, b.u + du * d
        if not wall.check(b, s, u):
            wall.move(b, s, u)
            b.st, b.ut, b.rt = b.s, b.u, b.r   # the QP L0 repair keeps this move (l0qp.py)
            return True
        d *= 0.5
    b.flag(label + ": no passing position within the limits")
    return False


def l1_flag_only(b):
    """True when b is flagged only because an L1 tension move found no
    passing position (no L0 / geometry / sliding flag).  Such a brick is
    retried in later iterations with l1_stack, since the stack moves of the
    bricks below shift it, and it is not reported as flagged if it ends up
    passing (loop.py)."""
    return b.flagged and any(n.startswith("L1 tension") for n in b.notes) and not any(
        n.startswith("L0") or n.startswith("L1 sliding") or n.startswith("L1 lintel")
        or "no load path" in n for n in b.notes)


def _movable(wall, b):
    return not hasattr(wall, "movable") or wall.movable(b)


def _stack(wall, b):
    """b and every brick it carries: the bricks in the courses above that bear
    (any contact area) on a brick already in the stack.  In running bond this
    is the load cone above b, widening about one brick per course.  Bricks
    that may not move (a concealed lintel) are left out and carry nothing on."""
    stack, layer = [b], set([b])
    for k in range(b.k + 1, len(wall.courses)):
        nxt = [c for c in wall.courses[k]
               if _movable(wall, c) and any(s in layer for s, _a, _cen in wall.supports(c))]
        if not nxt:
            break
        stack.extend(nxt)
        layer = set(nxt)
    return stack


def _stack_toward(wall, b, dir_xy, dist):
    """Move b and the stack it carries (_stack) by the same plan vector along
    dir_xy, so the joints inside the stack keep their geometry and only b's
    bearing on the course below (and the stack's edges) changes.  The step is
    halved down to min_step until no brick in the courses from b up has an L0
    failure it did not have before.  Returns the number of bricks moved
    (0 = nothing moved, b is not flagged: the caller falls back to _toward)."""
    p = wall.p
    ln = math.hypot(*dir_xy)
    if ln < EPS:
        return 0
    dx, dy = dir_xy[0] / ln, dir_xy[1] / ln
    stack = _stack(wall, b)
    if len(stack) < 2:
        return 0
    start = [(c, c.s, c.u, c.status) for c in stack]
    # moving the bricks of course j changes the checks of courses j and j + 1
    region = [c for k in range(b.k, len(wall.courses)) for c in wall.courses[k]]
    before = dict((c, wall.check(c)) for c in region)
    d = min(max(dist, p["min_step"]), move_cap(p))
    while d >= p["min_step"] - 1e-9:
        for c, s0, u0, _st in start:
            tx, ty, nx, ny = wall.course_axes(c, s0)
            wall.move(c, s0 + d * (dx * tx + dy * ty), u0 + d * (dx * nx + dy * ny))
        if all(wall.check(c) <= before[c] for c in region):
            for c in stack:
                c.st, c.ut, c.rt = c.s, c.u, c.r   # the QP L0 repair keeps this move (l0qp.py)
            return len(stack)
        for c, s0, u0, st in start:
            c.s, c.u, c.status = s0, u0, st
        d *= 0.5
    return 0


def _toward_support(wall, b):
    sup = wall.supports(b)
    tot = sum(a for _c, a, _cen in sup)
    cx, cy = wall.pose(b)[:2]
    if tot <= 0:
        return None
    sx = sum(wall.pose(c)[0] * a for c, a, _cen in sup) / tot
    sy = sum(wall.pose(c)[1] * a for c, a, _cen in sup) / tot
    return (sx - cx, sy - cy)


def l1_repair(wall, cra, log):
    """Step 6 moves.  Returns the number of bricks moved."""
    p = wall.p
    moved = 0
    if cra["state"] == "geometry":
        for b in cra["floating"]:
            b.flag("L1: block has no load path to course 0 (geometry)")
        log.append("L1: {} floating brick(s) - geometry problem".format(len(cra["floating"])))
        return 0
    if cra["state"] == "failed":
        # Likely sliding: tension cannot help.  The solve does not say which
        # bricks slide, so reduce the overhang of the most overhanging ones.
        ovs = [(abs(wall.overhang(b) or 0.0), b) for b in wall.bricks() if b.k > 0 and not b.flagged]
        worst = max([o for o, _b in ovs] or [0.0])
        if worst <= 1e-3:
            log.append("L1 failed with no overhang to reduce ({})".format(cra.get("error")))
            return 0
        sus = [b for o, b in ovs if o >= 0.9 * worst]
        log.append("L1 did not converge ({}); suspected sliding, reducing overhang of {} brick(s)"
                   .format(cra.get("error"), len(sus)))
        for b in sorted(sus, key=lambda b: -b.k):
            if "L1: suspected sliding" not in b.notes:
                b.notes.append("L1: suspected sliding")
            d = _toward_support(wall, b)
            if d and _toward(wall, b, d, p["slide_step"], "L1 sliding"):
                moved += 1
        return moved

    n_stack = n_carried = 0
    failing = [r for r in cra["interfaces"] if r["fails"]]
    # one move per brick: its worst interface, top-down
    worst = {}
    for r in failing:
        b = r["upper"]
        if b.k == 0 or (b.flagged and not (p["l1_stack"] and l1_flag_only(b))):
            continue
        if b not in worst or r["ratio"] > worst[b]["ratio"]:
            worst[b] = r
    for b in sorted(worst, key=lambda b: -b.k):
        r = worst[b]
        if hasattr(wall, "movable") and not wall.movable(b):
            # A concealed lintel stays at the opening head. Improve its
            # bearing by moving the jamb masonry, never the opening itself.
            c = r["lower"]
            if wall.movable(c):
                target = r.get("cop") or r["centroid"]
                dx = (target[0]-r["centroid"][0])/MM
                dy = (target[1]-r["centroid"][1])/MM
                if math.hypot(dx, dy) < EPS:
                    bx, by = wall.pose(b)[:2]; cx, cy = wall.pose(c)[:2]
                    dx, dy = bx-cx, by-cy
                if _toward(wall, c, (dx, dy), p["slide_step"], "L1 lintel bearing"):
                    moved += 1
            continue
        note = "L1: sigma_t/(f_t/SF) = {:.2f}".format(r["ratio"])
        b.notes.append(note)
        allow = p["f_t"] / p["SF"]
        if r["cop"] is not None and r["P"] > 0:
            ex = (r["cop"][0] - r["centroid"][0]) / MM
            ey = (r["cop"][1] - r["centroid"][1]) / MM
            e = math.hypot(ex, ey)
            pa = r["P"] / r["A"]
            e_ok = e * (allow + pa) / (r["sigma_t"] + pa) if r["sigma_t"] + pa > 0 else 0.0
            # the overlap centroid follows the brick by ~half the move
            dist = 2.0 * (e - e_ok)
            direction = (-ex, -ey)
        else:
            dist = p["slide_step"]
            direction = _toward_support(wall, b) or (0.0, 0.0)
        n = _stack_toward(wall, b, direction, dist) if p["l1_stack"] else 0
        if n:
            n_stack += 1
            n_carried += n - 1
            moved += 1
        elif _toward(wall, b, direction, dist, "L1 tension"):
            moved += 1
    if n_stack:
        log.append("L1: {} failing brick(s) moved together with the bricks they carry "
                   "({} carried moves)".format(n_stack, n_carried))
    return moved
