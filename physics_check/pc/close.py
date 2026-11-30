"""Step 2, before the fit: join the section pieces of each course and close gaps.

A horizontal cut through the surface can come out in several pieces (a seam
that has opened, a surface modelled in parts, an opening) or as one open
curve whose two ends nearly meet.  The job may therefore give a course as
several pieces (``"pieces"``, see loop.run_check).

With close_gap > 0 [mm]:

* Open pieces are joined end to end, nearest ends first, while the gap
  between two ends is at most close_gap.
* A chain whose own two ends are at most close_gap apart is closed into a
  ring (if it is longer than 2 * close_gap, so a short stub is not folded
  onto itself).
* Each gap is bridged by a cubic (Hermite) curve that leaves one piece along
  its end direction and enters the next along its start direction, both
  measured over brickL / 2, so the bricks there continue the course's
  curvature instead of cutting a straight chord across it.
* A larger gap stays open: a doorway is narrower than close_gap would never
  be, so set close_gap below the narrowest opening (and above the widest
  seam gap).

Of the resulting curves (closed pieces as cut, and the chains) the longest
is the course; the others are reported and left out.

close_gap = 0 (default) keeps the earlier behaviour: the longest piece, open
or closed as cut.

Bricks laid over a bridged gap are not backed by the surface; infill_bricks
finds them so the result can mark them.
"""

from __future__ import division

import math

from .fit import FitError
from .geom2d import Path2

BRIDGE_STEP = 10.0   # point spacing on a bridge curve [mm]
MIN_BRIDGE = 1.0     # gaps below this [mm] are joined without counting as a bridge


def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _length(pts, closed=False):
    n = sum(_dist(a, b) for a, b in zip(pts, pts[1:]))
    if closed and len(pts) > 2:
        n += _dist(pts[-1], pts[0])
    return n


def _back(pts, dist):
    """Last point of the polyline (walking back from its end) that is at
    least dist from the end; the first point if none is."""
    end = pts[-1]
    for i in range(len(pts) - 2, -1, -1):
        if _dist(pts[i], end) >= dist:
            return pts[i]
    return pts[0]


def _unit(a, b):
    d = _dist(a, b)
    return None if d < 1e-9 else ((b[0] - a[0]) / d, (b[1] - a[1]) / d)


def _end_dir(pts, look):
    """Unit direction in which the polyline leaves its last point, measured
    over its last `look` mm (robust to noise in the cut).  A chord gives the
    direction at its own midpoint, so the chords over the last and the
    second-last half of `look` are extrapolated to the end point: on a
    circle that is the exact tangent.  None for a degenerate piece."""
    end = pts[-1]
    qh, qf = _back(pts, 0.5 * look), _back(pts, look)
    t1 = _unit(qh, end)
    if t1 is None:
        return None
    t0 = _unit(qf, qh)
    if t0 is None:
        return t1
    a, b = _dist(qh, end), _dist(qf, qh)
    f = a / (a + b)            # chord midpoints at a/2 and a + b/2 back from the end
    tx, ty = t1[0] + f * (t1[0] - t0[0]), t1[1] + f * (t1[1] - t0[1])
    n = math.hypot(tx, ty)
    return (tx / n, ty / n) if n > 1e-9 else t1


def bridge(a_pts, b_pts, look):
    """Interior points (ends excluded) of a cubic Hermite curve from the last
    point of a_pts to the first point of b_pts, tangent to both pieces."""
    pa, pb = a_pts[-1], b_pts[0]
    m = _dist(pa, pb)
    n = int(math.ceil(m / BRIDGE_STEP))
    if n < 2:
        return []
    chord = ((pb[0] - pa[0]) / m, (pb[1] - pa[1]) / m)
    ta = _end_dir(a_pts, look) or chord
    tb = _end_dir(b_pts[::-1], look)            # leaves b backwards from its start
    tb = (-tb[0], -tb[1]) if tb else chord
    out = []
    for i in range(1, n):
        t = i / n
        t2, t3 = t * t, t * t * t
        h00, h10 = 2 * t3 - 3 * t2 + 1, t3 - 2 * t2 + t
        h01, h11 = -2 * t3 + 3 * t2, t3 - t2
        out.append((h00 * pa[0] + h10 * m * ta[0] + h01 * pb[0] + h11 * m * tb[0],
                    h00 * pa[1] + h10 * m * ta[1] + h01 * pb[1] + h11 * m * tb[1]))
    return out


def _join(a, b, look):
    """(a + bridge + b, [bridge end pairs]) for pieces a (first) and b."""
    d = _dist(a[-1], b[0])
    if d < 1e-6:
        return a + b[1:], []
    return a + bridge(a, b, look) + b, ([(a[-1], b[0], d)] if d >= MIN_BRIDGE else [])


def _chains(pieces, gap, look):
    """Join open pieces end to end while two ends are within gap.  Each chain
    starts from the longest piece left.  Returns [(pts, bridges)]."""
    left = sorted(pieces, key=_length, reverse=True)
    out = []
    while left:
        pts, bridges = list(left.pop(0)), []
        while True:
            best = None
            for idx, q in enumerate(left):
                for rev in (False, True):
                    qq = q[::-1] if rev else q
                    for at_end in (True, False):
                        d = _dist(pts[-1], qq[0]) if at_end else _dist(qq[-1], pts[0])
                        if d <= gap and (best is None or d < best[0]):
                            best = (d, idx, at_end, qq)
            if best is None:
                break
            _d, idx, at_end, qq = best
            left.pop(idx)
            pts, br = _join(pts, qq, look) if at_end else _join(qq, pts, look)
            bridges += br
        out.append((pts, bridges))
    return out


def _close(pts, bridges, gap, look):
    """(pts, closed, bridges): the chain closed into a ring if its two ends
    are within gap (and it is longer than 2 * gap), else as it is."""
    d = _dist(pts[-1], pts[0])
    if len(pts) < 3 or d > gap or _length(pts) <= 2.0 * gap:
        return pts, False, bridges
    if d < 1e-6:
        return pts[:-1], True, bridges
    end = pts[-1]
    pts = pts + bridge(pts, pts, look)
    if d >= MIN_BRIDGE:
        bridges = bridges + [(end, pts[0], d)]
    return pts, True, bridges


def _bridge_spans(path, bridges):
    """[{s: [s0, s1], gap}] on path for each bridge (end points pa, pb).  On a
    closed path a span that wraps the start has s1 > path.length."""
    spans = []
    for pa, pb, d in bridges:
        lo, hi = sorted((path.nearest(pa)[0], path.nearest(pb)[0]))
        if path.closed and hi - lo > 0.5 * path.length:
            lo, hi = hi, lo + path.length
        spans.append({"s": [lo, hi], "gap": d})
    return spans


def _read(sec):
    """[(pts, closed)] of one job section: {"points", "closed"} or
    {"pieces": [{"points", "closed"}, ...]}."""
    raw = sec["pieces"] if "pieces" in sec else [sec]
    out = []
    for piece in raw:
        pts = [(float(x), float(y)) for x, y in piece["points"]]
        closed = bool(piece.get("closed", False))
        if len(pts) >= 2 and _length(pts, closed) > 1e-6:
            out.append((pts, closed))
    return out


def close_sections(job_sections, p):
    """Join and close each course's section pieces (module docstring).

    Returns (sections, info, log): sections = [(pts, closed)] per course,
    bottom up, for fit.fit_sections; info = per course {"pieces", "closed",
    "bridges": [{"s": [s0, s1] (arc length along the course's section), "gap"
    [mm]}], "left_out": [length of each curve not used [mm]], "end_gap"
    (open course: distance between its ends [mm])}; log = report lines.
    """
    gap = max(0.0, float(p["close_gap"]))
    look = 0.5 * p["brickL"]
    sections, info = [], []
    for k, sec in enumerate(job_sections):
        raw = _read(sec)
        if not raw:
            raise FitError("course {}: the section has no usable curve".format(k))
        if gap > 0:
            cands = [(pts, True, []) for pts, closed in raw if closed]
            for pts, br in _chains([pts for pts, closed in raw if not closed], gap, look):
                cands.append(_close(pts, br, gap, look))
        else:
            cands = [(pts, closed, []) for pts, closed in raw]
        cands.sort(key=lambda c: _length(c[0], c[1]), reverse=True)
        pts, closed, bridges = cands[0]
        path = Path2(pts, closed)
        sections.append((pts, closed))
        info.append({
            "pieces": len(raw), "closed": closed,
            "bridges": _bridge_spans(path, bridges),
            "left_out": [_length(c[0], c[1]) for c in cands[1:]],
            "end_gap": None if closed else _dist(pts[0], pts[-1]),
        })
    return sections, info, _log(info, gap)


def _log(info, gap):
    log = []
    bridged = [(k, max(b["gap"] for b in c["bridges"]), len(c["bridges"]))
               for k, c in enumerate(info) if c["bridges"]]
    if bridged:
        log.append("sections: course(s) joined across gaps (close_gap = {:.0f} mm; course: "
                   "largest gap [mm] x gaps): ".format(gap) + ", ".join(
                       "{}: {:.0f}{}".format(k, g, " x{}".format(n) if n > 1 else "")
                       for k, g, n in bridged))
    left = [(k, c) for k, c in enumerate(info) if c["left_out"]]
    if left:
        log.append("sections: only the longest curve of a course is used; left out: " + ", ".join(
            "course {} ({} curve(s), longest {:.0f} mm)".format(k, len(c["left_out"]),
                                                               max(c["left_out"]))
            for k, c in left) + ("" if gap > 0 else "; set close_gap to join pieces across gaps"))
    if gap > 0 and any(c["closed"] for c in info):
        still = [(k, c["end_gap"]) for k, c in enumerate(info) if not c["closed"]]
        if still:
            log.append("sections: open course(s), ends further apart than close_gap (course: "
                       "end gap [mm]): " + ", ".join("{}: {:.0f}".format(k, g) for k, g in still))
    return log


def infill_bricks(wall, sections, info):
    """Bricks laid over a bridged gap (not backed by the surface): a brick
    whose extent along its course's section overlaps a bridge span.
    sections, info: as returned by close_sections."""
    out = set()
    for k, row in enumerate(wall.courses):
        spans = [b["s"] for b in info[k]["bridges"]]
        if not spans:
            continue
        path = Path2(*sections[k])
        shifts = (-path.length, 0.0, path.length) if path.closed else (0.0,)
        for b in row:
            cx, cy = wall.pose(b)[:2]
            s = path.nearest((cx, cy))[0]
            lo, hi = s - 0.5 * b.length, s + 0.5 * b.length
            if any(lo < s1 + sh and hi > s0 + sh for s0, s1 in spans for sh in shifts):
                out.add(b)
    return out
