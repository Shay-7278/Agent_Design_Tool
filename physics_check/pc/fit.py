"""Step 2: offset and align each course section, and choose its brick count.

The count chosen here places course 0 and closed courses.  Open courses
above an open course are re-laid in l0.settle_counts by wall.place_bond
(each brick over a head joint of the course below); the count below is
used for them only if no joint below falls on their line.

Open courses follow the baseline.gh layout (L = brickL, g = head_joint):

* Each course is trimmed at both ends: by L + g/2 on even courses, L + g on
  odd courses.  What is left is the course's middle curve.
* Each course gets its own middle-brick count m, so the middle joints
  (middle curve / m - L) stay near g on walls whose courses differ in
  length.  Even courses: the m whose joint is closest to g within
  [min_head, max_head] (``course_count``; if none is in range, the largest
  m with joint >= min_head).  Odd courses keep the m of the course below,
  so they stay bonded over its joints, unless their joint would then be
  under min_head or wider than both max_head and their own choice.
  (baseline.gh shares one m, from the shortest course, across the whole
  wall; on a wall that bulges, the longer courses then get joints wider
  than a brick.)
* Even course: a full brick flush with each end, plus m bricks centred in m
  equal cells of the middle curve.  m + 2 bricks.
* Odd course: a half brick (L/2) flush with each end, plus m + 1 bricks on the
  cell boundaries of the middle curve, so they sit over the joints of the
  course below when it has the same m.  m + 3 bricks.

Where m changes between two courses the upper course's joints no longer
line up with the middle of the bricks below; L0 then checks contact and
overhang there as anywhere else.  The two trims make the end joints about g:
on odd courses the joint next to each half brick is exactly g; on even
courses the joint next to each end brick is g/2 + (cell - L)/2, i.e. about
g when the cell is about L + g.

Closed courses get the per-course count from ``course_count``; course 0 and a
ring over an open course keep it and are placed evenly with the
offset_distance running bond.  A ring over a ring is re-laid in
l0.settle_counts by wall.place_ring_bond, over the joints of the ring below.

The Z scaling and the section cuts need Rhino and live in
``physics_check_gh.py``; this module gets the cut sections as plan polylines.
"""

from __future__ import division

import math

from .geom2d import Path2, offset_polyline, poly_signed_area


class FitError(Exception):
    pass


def _insert_nearest(pts, closed, p):
    """Index of p's nearest point on the polyline, inserting it as a vertex."""
    path = Path2(pts, closed)
    s, _ = path.nearest(p)
    q = path.point(s)
    i, _t = path._locate(s)
    pts = list(path.pts)
    pts.insert(i + 1, q)
    return pts, i + 1


def align_sections(sections):
    """Give every course the same start and direction as course 0.

    Contours of each course can start at different seams or run in opposite
    directions; the running bond needs them aligned.
    """
    pts0, closed0 = sections[0]
    start = pts0[0]
    area0 = poly_signed_area(pts0) if closed0 else None
    out = [(list(pts0), closed0)]
    for pts, closed in sections[1:]:
        pts = list(pts)
        if closed:
            if area0 is not None and (poly_signed_area(pts) > 0) != (area0 > 0):
                pts = pts[::-1]
            pts, j = _insert_nearest(pts, True, start)
            pts = pts[j:] + pts[:j]
        else:
            d0 = math.hypot(pts[0][0] - start[0], pts[0][1] - start[1])
            d1 = math.hypot(pts[-1][0] - start[0], pts[-1][1] - start[1])
            if d1 < d0:
                pts = pts[::-1]
        out.append((pts, closed))
    return out


def end_trim(k, p):
    """Arc length cut from each end of open course k to leave its middle curve."""
    L, g = p["brickL"], p["head_joint"]
    return L + g if k % 2 == 1 else L + 0.5 * g


def middle_length(path, k, p):
    """Length of open course k's middle curve [mm]."""
    return path.length - 2.0 * end_trim(k, p)


def middle_count(mid, k, below, p):
    """(m, middle head joint) for an open course with a middle curve of
    length mid [mm]; below = the middle-brick count of course k - 1 if that
    course is open, else None.

    Even courses: the count whose joint (mid / m - brickL) is closest to
    head_joint within [min_head, max_head] (course_count; if no count gives
    a joint in that range, the largest with joint >= min_head).  Odd courses
    keep the count of the course below, so their bricks stay on the joints
    below, unless that joint is under min_head or above both max_head and
    the joint of their own choice.  Returns (0, None) if not even one middle
    brick fits.
    """
    own = course_count(mid, False, p)
    if k % 2 == 1 and below:
        j = mid / below - p["brickL"]
        j_max = max(p["max_head"], own[1] if own[0] else p["max_head"])
        if p["min_head"] - 1e-6 <= j <= j_max + 1e-6:
            return below, j
    return own


def course_count(length, closed, p):
    """(bricks, head joint) for a closed course centreline of this length [mm].

    A course of n bricks spans n * (brickL + joint), so joint = length / n -
    brickL.  Picks the n whose joint is closest to head_joint within
    [min_head, max_head]; if no n gives a joint in that range, the largest n
    with joint >= min_head.  Returns (0, None) if fewer than three fit.
    """
    L, hj = p["brickL"], p["head_joint"]
    n_max = int(math.floor(length / (L + p["min_head"]) + 1e-9))
    n_min = int(math.ceil(length / (L + p["max_head"]) - 1e-9))
    if n_max < (3 if closed else 1):
        return 0, None
    n_nom = int(round(length / (L + hj)))
    n = n_max if n_min > n_max else max(n_min, min(n_max, n_nom))
    n = max(n, 1)
    return n, length / n - L


def surface_lean(paths, max_overhang):
    """How far the surface itself leans, from the course centrelines.

    Returns (lean, need): lean[k] = the largest sideways distance from a
    point of course k's centreline to course k - 1's centreline, signed (+ =
    towards the +X side of course k - 1) [mm] (0 for course 0); need[k] = how
    far the bricks lag behind the surface at that worst point if every course
    steps at most max_overhang from the one below: the bricks step towards
    where the surface is, clamped to +/- max_overhang, so they catch up again
    where the surface leans back.  An estimate (worst points of different
    courses need not line up, and the QP spreads the deviation over the
    courses above and below): the bricks must depart from the surface about
    this much to pass L0.  Points of course k beyond the ends of an open
    course k - 1 (a ring over an opening) have nothing below and are skipped.
    """
    lean, need = [0.0], [0.0]
    lag = 0.0
    for k in range(1, len(paths)):
        lo = paths[k - 1]
        near = [lo.nearest(q) for q in paths[k].pts]
        lats = [lat for s, lat in near
                if lo.closed or 1e-6 < s < lo.length - 1e-6] or [0.0]
        lean.append(max(lats, key=abs))
        want = lag + lean[-1]                      # where the bricks would need to step
        lag = want - max(-max_overhang, min(max_overhang, want))
        need.append(abs(lag))
    return lean, need


CLAMP_MARGIN = 20.0   # mm kept inside max_overhang / min_balance by clamp_paths
CLAMP_STEP = 10.0     # clamp_paths: point spacing of the built course lines [mm]
LAG_FULL = 20.0       # clamp_paths: lag behind the surface [mm] at which a course line
                      # is fully smoothed over a brick length (less lag: blended)


def _ray_hit(path, o, d):
    """Signed distance t of the nearest crossing of the line o + t d with the
    polyline path, or None."""
    best = None
    for a, b in path.segs:
        sx, sy = b[0] - a[0], b[1] - a[1]
        den = d[0] * sy - d[1] * sx
        if abs(den) < 1e-12:
            continue
        qx, qy = a[0] - o[0], a[1] - o[1]
        t = (qx * sy - qy * sx) / den
        u = (qx * d[1] - qy * d[0]) / den
        if -1e-9 <= u <= 1.0 + 1e-9 and (best is None or abs(t) < abs(best)):
            best = t
    return best


def _end_s(lo, q, end):
    """Arc position on lo (extrapolated past its ends) of the point q."""
    s, _lat = lo.nearest(q)
    f_s = 0.0 if end == 0 else lo.length
    if abs(s - f_s) > 1e-6:
        return s
    f_pt = lo.point(f_s)
    tx, ty = lo.tangent(f_s + (0.5 if end == 0 else -0.5), 0.5)
    return f_s + (q[0] - f_pt[0]) * tx + (q[1] - f_pt[1]) * ty


def clamp_paths(paths, p):
    """Step 2a: build each course line over the course below.

    Where the surface leans or flares further per course than a brick can
    overhang, bricks fitted to it would float.  Bottom up, course k is built
    along the (already built) line of course k - 1: at points every
    CLAMP_STEP mm along it, the surface course k is found along its normal,
    and the new line follows it there, but at most max_overhang -
    CLAMP_MARGIN to either side (smoothed over brickL / 2).  Where the
    surface stays within that, the line is the surface; where it leans
    further, the line is the course below offset by the limit, so the moves
    add up course by course (the surface lag of surface_lean) and give way
    where the surface leans back.  Built this way the line is as fair as the
    one below and cannot fold over itself, however far it is from the
    surface.  An open course spans the surface course's ends, but runs past
    the ends of the course below by no more than an end half brick allows.

    A course that is closed while the course below is open, or the other way
    round (the top or the bottom of an opening), is not built over the
    course below: a ring cannot follow an open line, and an open line has no
    ends on a ring.  Its line is the surface section itself.

    The bricks are then counted and placed on these lines, and the fitted
    position is on them.  Returns (paths, [largest sideways distance from the
    surface per course [mm]], [mm cut from the course's ends], [courses whose
    line follows the surface because they switch between open and closed]).
    """
    lim = max(0.0, p["max_overhang"] - CLAMP_MARGIN)
    half = 0.5 * p["brickL"]
    allow = max(0.0, 0.25 * p["brickL"] - p["min_balance"] - CLAMP_MARGIN)
    stage = bool(p.get("stage_fit"))
    reach = max(0.0, 0.5 * p["brickW"] - p.get("stage_fit_margin", 0.0))
    out, moves, trims, switched, tight = [paths[0]], [0.0], [0.0], [], [0]
    if stage:
        paths[0].hist = [[] for _ in paths[0].pts]
    for k in range(1, len(paths)):
        lo, surf = out[k - 1], paths[k]
        if surf.closed != lo.closed:
            if stage:
                surf.hist = [[] for _ in surf.pts]     # a new column starts here
            out.append(surf)
            moves.append(0.0)
            trims.append(0.0)
            switched.append(k)
            tight.append(0)
            continue
        closed = surf.closed
        if closed:
            s_a, s_b, cut = 0.0, lo.length, 0.0
        else:
            ea = _end_s(lo, surf.pts[0], 0)
            eb = _end_s(lo, surf.pts[-1], 1)
            s_a, s_b = max(ea, -allow), min(eb, lo.length + allow)
            cut = max(s_a - ea, eb - s_b, 0.0)
        n = max(2, int(math.ceil((s_b - s_a) / CLAMP_STEP)) + (0 if closed else 1))
        ss = [s_a + (s_b - s_a) * i / (n if closed else n - 1) for i in range(n)]
        base, nrm, off, lag, hists, bounds = [], [], [], [], [], []
        n_tight = 0
        for s in ss:
            o = lo.point(s)
            tx, ty = lo.tangent(s, half)
            nv = (ty, -tx)
            hit = _ray_hit(surf, o, nv)
            if hit is None:
                hit = -surf.nearest(o)[1]       # no crossing: sideways distance instead
            if stage:
                h = _column_at(lo, s)
                e, lo_b, hi_b, ok = _stage_pick(h, hit, lim, reach,
                                                min(STAGE_LOOK, len(paths) - 1 - k))
                n_tight += 0 if ok else 1
                hists.append(h)
                bounds.append((lo_b, hi_b))
            else:
                e = max(-lim, min(lim, hit))
            base.append(o)
            nrm.append(nv)
            off.append(e)
            lag.append(abs(hit - e))            # how far the line stays behind the surface

        def nbrs(i, w):
            return [(i + j) % n if closed else min(max(i + j, 0), n - 1) for j in range(-w, w + 1)]

        def avg(vals, w):
            return [sum(vals[j] for j in nbrs(i, w)) / (2 * w + 1) for i in range(n)]

        # Where the line lags the surface, smooth over a full brick length
        # (+/- half a brick): a lag narrower than a brick makes a corner a
        # straight brick cannot follow.  Where it follows the surface, keep
        # the short window, so it stays on the surface.  Blend weight: lag
        # / LAG_FULL (capped at 1), spread over a brick length either side so
        # the edges of a lagging stretch are smoothed too.
        win_s = int(round(0.25 * half / CLAMP_STEP))
        win = int(round(half / CLAMP_STEP))
        wl = [min(1.0, x / LAG_FULL) for x in lag]
        wl = avg([max(wl[j] for j in nbrs(i, win)) for i in range(n)], win)
        short, long_ = avg(off, win_s), avg(off, win)
        sm = [(1.0 - w) * a + w * b for w, a, b in zip(wl, short, long_)]
        pts = [(o[0] + e * nv[0], o[1] + e * nv[1]) for o, e, nv in zip(base, sm, nrm)]
        # offsetting along the normals of the line below keeps (and on the
        # concave side sharpens) its bends, so where it lags also fair the
        # points themselves over a brick length (open: the window shrinks at
        # the ends, which stay)
        fair = []
        for i in range(n):
            w = win if closed else min(win, i, n - 1 - i)
            js = [(i + j) % n for j in range(-w, w + 1)]
            fx = sum(pts[j][0] for j in js) / len(js)
            fy = sum(pts[j][1] for j in js) / len(js)
            fair.append(((1.0 - wl[i]) * pts[i][0] + wl[i] * fx, (1.0 - wl[i]) * pts[i][1] + wl[i] * fy))
        pts = fair
        if stage:
            # smoothing can push a point past its column bounds: clamp the
            # sideways part again (keep the part along the course), then
            # carry the column history up to the new line
            new_h = []
            for i in range(n):
                o, nv = base[i], nrm[i]
                dx, dy = pts[i][0] - o[0], pts[i][1] - o[1]
                e = dx * nv[0] + dy * nv[1]
                ec = max(bounds[i][0], min(bounds[i][1], e))
                if ec != e:
                    pts[i] = (pts[i][0] + (ec - e) * nv[0], pts[i][1] + (ec - e) * nv[1])
                new_h.append(_column_up(hists[i], ec))
        line = Path2(pts, closed)
        if stage:
            line.hist = new_h[:len(line.pts)]
        out.append(line)
        moves.append(max(abs(surf.nearest(q)[1]) for q in pts[::5]))
        trims.append(cut)
        tight.append(n_tight)
    return out, moves, trims, switched, tight


# -- construction-stage fit (p["stage_fit"]) ---------------------------------
#
# At each point along the wall the courses form a column.  While the wall is
# built, the courses above any course j (as laid so far) must have their
# centre within course j's bed: |mean(x_i, i = j+1..K) - x_j| <= reach, with
# x the sideways position of each course there and reach = brickW / 2 -
# stage_fit_margin (equal weight per course).  A column entry per course j
# below holds (D = x_top - x_j, A = sum(x_i - x_j, i = j+1..top), c = number
# of courses above j).  It ignores the load spread along the wall and the
# stiffness of a wall curved in plan, so it is conservative there; the stage
# check (stages.py) is the real test.

def _column_at(line, s):
    """Column history of the point of `line` nearest to arc position s."""
    import bisect
    hist = line.hist
    if not hist:
        return []
    if line.closed:
        s = s % line.length
    s = max(0.0, min(line.length, s))
    i = bisect.bisect_left(line.cum, s)
    if i > 0 and (i >= len(line.cum) or s - line.cum[i - 1] < line.cum[i] - s):
        i -= 1
    return hist[min(i, len(hist) - 1)]


def _stage_bounds(hist, lim, reach):
    """Sideways offset interval of the next course over a point with column
    history hist: within max_overhang (lim), the course below (|e| <= reach,
    j = top), and for every course j further down, the centre of the courses
    above j within reach of it.  Returns (low, high, feasible); when the
    bounds cross, both are the middle of the crossing (the least violation)."""
    low, high = -min(lim, reach), min(lim, reach)
    for D, A, c in hist:
        n = c + 1
        low = max(low, -reach * n - A - D)
        high = min(high, reach * n - A - D)
    if low <= high:
        return low, high, True
    mid = 0.5 * (low + high)
    return mid, mid, False


def _column_up(hist, e):
    """Column history one course up, the new course offset e sideways."""
    out = [(D + e, A + D + e, c + 1) for D, A, c in hist]
    out.append((e, e, 1))
    return out


STAGE_LOOK = 8      # stage_fit: courses simulated ahead (_stage_pick)
STAGE_SCAN = 2.0    # stage_fit: step of the offsets tried back from the target [mm]


def _recoverable(hist, lim, reach, ahead):
    """True when `ahead` more courses can be laid over a column with history
    hist, each staying as close over the one below as the rule allows (so
    it steps back at most max_overhang where it has to)."""
    for _ in range(ahead):
        low, high, ok = _stage_bounds(hist, lim, reach)
        if not ok:
            return False
        hist = _column_up(hist, max(low, min(high, 0.0)))
    return True


def _stage_pick(hist, target, lim, reach, ahead):
    """Offset of the next course: the one closest to target within the
    column bounds after which the courses above can still meet the rule
    (_recoverable).  Returns (offset, low, high, feasible); [low, high] is
    the range smoothing may move it in (the bounds, cut at the offset on the
    side the target was cut back from)."""
    low, high, ok = _stage_bounds(hist, lim, reach)
    if not ok:
        return low, low, high, False
    e = max(low, min(high, target))
    step = STAGE_SCAN if e >= 0.0 else -STAGE_SCAN      # try back towards the other side
    tried = e
    while low - 1e-9 <= tried <= high + 1e-9:
        if ahead <= 0 or _recoverable(_column_up(hist, tried), lim, reach, ahead):
            if tried < e:
                return tried, low, tried, True
            if tried > e:
                return tried, tried, high, True
            return tried, low, high, True
        tried -= step
    return e, low, high, False


def fit_sections(sections, p):
    """Offset to the centreline, align, and choose each course's brick count.

    sections: [(pts [(x, y)], closed)] per course, bottom up, already cut from
    the Z-scaled surface.  Returns ([Path2], [count], [middle head joint]),
    where count is the course's middle-brick count m on open courses (see the
    module docstring) and the total brick count on closed courses.
    """
    secs = [(offset_polyline(pts, closed, p["face_offset"]), closed) for pts, closed in sections]
    secs = align_sections(secs)
    surface = [Path2(pts, closed) for pts, closed in secs]
    paths, moves, trims, switched, tight = clamp_paths(surface, p)

    counts, joints = [], []
    for k, path in enumerate(paths):
        if path.closed:
            n, j = course_count(path.length, True, p)
            if n == 0:
                raise FitError(
                    "course {}: centreline is {:.1f} mm, too short for 3 bricks of "
                    "brickL + min_head = {:.1f} mm".format(
                        k, path.length, p["brickL"] + p["min_head"]))
        else:
            below = counts[k - 1] if k > 0 and not paths[k - 1].closed else None
            n, j = middle_count(middle_length(path, k, p), k, below, p)
            if n == 0:
                need = 2 * end_trim(k, p) + p["brickL"] + p["min_head"]
                raise FitError(
                    "course {}: centreline is {:.1f} mm, too short for the end bricks plus one "
                    "middle brick ({:.1f} mm)".format(k, path.length, need))
        counts.append(n)
        joints.append(j)
    return paths, counts, joints, {"surface": surface, "moves": moves, "trims": trims,
                                   "switched": switched, "tight": tight}
