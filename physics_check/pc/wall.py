"""Wall model: bricks placed on the fitted course centrelines, and the
per-brick L0 measures (step 3)."""

from __future__ import division

import math

from .geom2d import overlap, overlap_poly, rect_gap
from .params import cantilever_step

TIE = 1e4   # place_ring_bond: weight of "the joints add up to the ring length"
W_CLOSE = 10.0   # place_ring_bond: weight holding the closing brick over an opening's gap


class Brick(object):
    __slots__ = ("k", "i", "s", "u", "r", "s0", "u0", "r0", "st", "ut", "rt", "length",
                 "status", "notes")

    def __init__(self, k, i, s, length):
        self.k, self.i = k, i
        self.length = length    # along the course: brickL, or brickL / 2 for a half brick
        self.s = self.s0 = s
        self.u = self.u0 = 0.0
        self.r = self.r0 = 0.0  # rotation in plan from the course direction [rad], CCW +
        # target the QP L0 repair pulls the brick back to: the fitted
        # position, or where L1 last moved it (l0qp.py)
        self.st, self.ut, self.rt = s, 0.0, 0.0
        self.status = "passed"
        self.notes = []

    @property
    def flagged(self):
        return self.status == "flagged"

    def flag(self, note):
        self.status = "flagged"
        if note not in self.notes:
            self.notes.append(note)


class Wall(object):
    """Bricks placed on the fitted course centrelines.

    Each brick is (s, u): arc position along its course centreline and lateral
    offset along the brick's X axis.  Its orientation follows the course chord
    over the brick length.  counts[k] is what fit_sections chose for course k:
    the course's middle-brick count m on an open course, the total on a closed one.
    """

    def __init__(self, paths, z_base, p, counts, edges=None, reach=None):
        self.p = p
        self.paths = paths
        # surface edges of each course on its line: (0, length), except on an
        # open course whose line is extended into an opening (opening.py)
        self.edges = list(edges) if edges else [(0.0, pa.length) for pa in paths]
        self.corbel_reach = dict(reach or {})   # {course: how far a corbel end may pass its edge}
        self.corbel = set()                     # courses laid with corbel ends (place_bond)
        self.corbel_dev = {}                    # {corbel course: (start, end) as end_dev}
        self.ring_gap = set()                   # rings bonded over an open course (place_ring_bond)
        self.closing = {}                       # {ring course: brick centred over the gap}
        self.z_base = z_base
        self.L, self.W, self.H = p["brickL"], p["brickW"], p["brickH"]
        self.pitch = p["brickH"] + p["mortar_t"]
        self.courses = [[] for _ in paths]
        self.steps = [0.0 for _ in paths]
        self.widened = [False for _ in paths]   # joints allowed past max_head
        self.counts = list(counts)
        self.dropped = []                       # bricks removed by the L0 repair (l0qp.py)
        self.end_dev = {}                       # {course: (start, end) deviation [mm]} (place_bond)
        self.bond_change = {}                   # {course: middle bricks inserted (+) / removed (-)}
        self.ring_change = {}                   # {ring course: bricks inserted (+) / removed (-)
                                                #  vs the joints below} (place_ring_bond)
        self.end_cut = {}                       # {course: (start, end) end-fill pieces left out
                                                #  by end_support; a full -> half swap counts 0.5}
        for k, n in enumerate(counts):
            self.place_course(k, n)

    def place_course(self, k, n, widen=False):
        """Place course k from its count n and replace its bricks.

        Open course (n = middle-brick count m, layout of baseline.gh, see
        fit.py): even courses get a full brick flush with each end and m
        bricks centred in m equal cells of the middle curve; odd courses get a
        half brick flush with each end and m + 1 bricks on the cell
        boundaries.  fit.py picks m so the middle joints are within
        [min_head, max_head]; settle_counts may later drop a brick, so the
        joints are not capped at max_head (widened).

        Closed course (n = total): n bricks evenly spaced, odd courses
        shifted by offset_distance; widen=True only marks joints past
        max_head as allowed.  Used for a ring on course 0 or over an open
        course; a ring over a ring is laid by place_ring_bond instead.
        """
        path = self.paths[k]
        L = self.L
        self.counts[k] = n
        if path.closed:
            step = path.length / n
            self.widened[k] = bool(widen) and step > L + self.p["max_head"]
            self.steps[k] = step
            off = self.p["offset_distance"] if k % 2 == 1 else 0.0
            self.courses[k] = [Brick(k, i, ((i + 0.5) * step + off) % path.length, L)
                               for i in range(n)]
            return

        g = self.p["head_joint"]
        odd = k % 2 == 1
        trim = L + g if odd else L + 0.5 * g        # = fit.end_trim(k, p)
        e0, e1 = self.edges[k]
        cell = (e1 - e0 - 2.0 * trim) / n
        self.steps[k] = cell
        self.widened[k] = True
        if odd:
            end_len = 0.5 * L
            middle = [trim + i * cell for i in range(n + 1)]
        else:
            end_len = L
            middle = [trim + (i + 0.5) * cell for i in range(n)]
        placed = ([(e0 + 0.5 * end_len, end_len)] + [(e0 + s, L) for s in middle]
                  + [(e1 - 0.5 * end_len, end_len)])
        self.courses[k] = [Brick(k, i, s, ln) for i, (s, ln) in enumerate(placed)]

    def place_bond(self, k):
        """Place open course k over the head joints of course k - 1 (course
        k - 1 must be placed and settled).

        Every brick of the bond is a full brick centred over a head joint of
        the course below (the joint's midpoint projected onto course k's
        line), so it bears on the two bricks either side of that joint, and
        each brick below carries two above: the running bond holds whatever
        the course lengths.  The middle bricks' contacts come first, so the
        bond bricks are not clipped to the surface edge: every joint below
        whose projection lands on the course line gets its brick, even if
        that brick hangs past the edge (by at most half a brick).  Joints
        that project past the course line's ends are left out.

        Each end gap (between the outermost bond brick and the surface edge)
        is then filled, packed against the bond: full bricks while one fits,
        then a half bat if one fits (each piece needs its length + min_head;
        joints at head_joint, or less down to min_head when the gap is
        tight).  A piece counts as fitting when it runs past the edge by at
        most end_overrun [mm]; otherwise the fill stays inside the edge (a
        gap that misses a full brick by a fraction of a millimetre would
        otherwise get a half bat and leave the end of the course open).  A
        leftover gap smaller than a half bat is left open.  The course gains
        or loses bricks only at its ends.

        With end_support on, each end piece must also bear on course k - 1
        by itself (min_contact, min_balance): where the course below stops
        short of the edge, the fill is cut back (a full brick becomes a half
        bat, or pieces are left out) so the end steps back over the open gap
        instead of hanging over it.  A piece whose outer end runs past the
        end of its contact below by more than end_max_cantilever is cut back
        the same way.  Pieces left out: self.end_cut[k].

        The surface edges are self.edges[k] on the course line (its ends,
        unless the line is extended into an opening, opening.py).  A corbel
        course (k in self.corbel) fills its ends past the edge into the
        opening instead (_corbel_end) and records self.corbel_dev[k] in
        place of end_dev / end_cut.

        Records self.end_dev[k] = (start, end): signed distance of each
        course end from the surface edge [mm] (+ = open gap short of the
        edge, - = bond brick past it).  Returns False (and places nothing) if
        no joint below falls on the course line."""
        p = self.p
        L, path = self.L, self.paths[k]
        below = sorted(self.courses[k - 1], key=lambda b: b.s)
        ss = []
        for a, b in zip(below, below[1:]):
            ax, ay, atx, aty = self.pose(a)[:4]
            bx, by, btx, bty = self.pose(b)[:4]
            ea = (ax + atx * 0.5 * a.length, ay + aty * 0.5 * a.length)
            sb = (bx - btx * 0.5 * b.length, by - bty * 0.5 * b.length)
            ss.append(path.nearest((0.5 * (ea[0] + sb[0]), 0.5 * (ea[1] + sb[1])))[0])
        # nearest() clamps to the line's ends: a joint at s = 0 or s = length
        # lies beyond the course line
        ss = sorted(s for s in ss if 1e-6 < s < path.length - 1e-6)
        if not ss:
            return False

        lo_h, hi_h, hj = p["min_head"], p["max_head"], p["head_joint"]
        tol = p["end_overrun"] + 1e-6
        ss, change = self._bond_middle(k, ss, lo_h, hi_h, hj)

        def fill(gap):
            """(pieces outward from the bond, joint, leftover gap at the edge)
            for a gap [mm] between the bond's outermost brick and the edge.
            The leftover is negative when the last piece runs past the edge
            (by at most end_overrun)."""
            lens = []
            rest = gap
            while rest >= L + lo_h - tol:
                lens.append(L)
                rest -= L + lo_h
            if rest >= 0.5 * L + lo_h - tol:
                lens.append(0.5 * L)
            if not lens:
                return [], 0.0, gap
            g = max(lo_h, min(hj, (gap - sum(lens)) / len(lens)))
            return lens, g, gap - sum(lens) - len(lens) * g

        def spacing(gap, lens):
            g = max(lo_h, min(hj, (gap - sum(lens)) / len(lens))) if lens else 0.0
            return g, gap - sum(lens) - len(lens) * g

        def end(start, sign, gap):
            """(pieces, leftover, pieces left out) for one end.  With
            end_support on, the fill is cut back from the edge until every
            piece bears on the course below (a full brick that does not is
            first tried as a half bat): an open gap below is stepped back
            (racked) instead of bridged by a piece that would need holding."""
            lens, _g, dev = fill(gap)
            if not lens:
                return [], dev, 0
            cands = [lens]
            if p["end_support"]:
                for n in range(len(lens), -1, -1):
                    if n < len(lens):
                        cands.append(lens[:n])
                    if n and lens[n - 1] == L:
                        cands.append(lens[:n - 1] + [0.5 * L])
            for c in cands:
                g, dev = spacing(gap, c)
                pcs = self._lay(start, sign, c, g)
                if not p["end_support"] or all(self._bears(k, s, ln, sign) for s, ln in pcs):
                    return pcs, dev, len(lens) - len(c) + 0.5 * sum(
                        1 for a, b in zip(lens, c) if a != b)
            return [], gap, len(lens)

        e0, e1 = self.edges[k]
        self.end_cut.pop(k, None)
        self.end_dev.pop(k, None)
        self.corbel_dev.pop(k, None)
        if k in self.corbel:
            rel0, pcs0, dev0 = self._corbel_end(k, ss, -1)
            rel1, pcs1, dev1 = self._corbel_end(k, ss[rel0:], 1)
            placed = [(s, L) for s in ss[rel0:len(ss) - rel1]] + pcs0 + pcs1
            self.corbel_dev[k] = (dev0, dev1)
        else:
            placed = [(s, L) for s in ss]
            pcs0, dev0, cut0 = end(ss[0] - 0.5 * L, -1, ss[0] - 0.5 * L - e0)
            pcs1, dev1, cut1 = end(ss[-1] + 0.5 * L, 1, e1 - (ss[-1] + 0.5 * L))
            placed += pcs0 + pcs1
            if cut0 or cut1:
                self.end_cut[k] = (cut0, cut1)
            self.end_dev[k] = (dev0, dev1)
        placed.sort()
        self.courses[k] = [Brick(k, i, s, ln) for i, (s, ln) in enumerate(placed)]
        self.counts[k] = len(placed)
        self.steps[k] = ((ss[-1] - ss[0]) / (len(ss) - 1)) if len(ss) > 1 else L + p["head_joint"]
        self.widened[k] = False
        self.bond_change[k] = change
        return True

    @staticmethod
    def _lay(start, sign, lens, g):
        """Centres of the pieces packed outward from the bond edge at start
        (sign -1 = towards s = 0), each after a joint g: [(s, length)]."""
        out, cur = [], start
        for ln in lens:
            cur += sign * g
            out.append((cur + sign * 0.5 * ln, ln))
            cur += sign * ln
        return out

    def _bears(self, k, s, ln, sign):
        """End piece of course k at s rests on course k - 1 by itself:
        contact and balance as the L0 check (min_contact, min_balance), and
        its outer end (sign +1 = towards s = length) runs past the end of
        its contact by at most end_max_cantilever."""
        p = self.p
        b = Brick(k, -1, s, ln)
        sup = self.supports(b)
        tot = sum(a for _c, a, _cen in sup)
        if tot < p["min_contact"] * ln * self.W:
            return False
        ends = self.balance_ends(b)
        if ends is None or min(ends.values()) < p["min_balance"] - 1e-6:
            return False
        cap = p["end_max_cantilever"]
        cant = 0.5 * ln - ends["t+" if sign > 0 else "t-"]
        return cap <= 0 or cant <= cap + 1e-6

    def course_tip(self, k, sign, on=None):
        """Arc position on course `on`'s line (default k) of the outer end
        of course k's last (sign +1) or first (sign -1) brick."""
        row = sorted(self.courses[k], key=lambda b: b.s)
        b = row[-1] if sign > 0 else row[0]
        cx, cy, tx, ty = self.pose(b)[:4]
        h = sign * 0.5 * b.length
        return self.paths[k if on is None else on].nearest((cx + tx * h, cy + ty * h))[0]

    def opening_gap(self, k):
        """Open course k: straight distance between the outer ends of its
        last and first bricks [mm] (the gap it leaves at its opening)."""
        row = sorted(self.courses[k], key=lambda b: b.s)
        a, b = row[-1], row[0]
        ax, ay, atx, aty = self.pose(a)[:4]
        bx, by, btx, bty = self.pose(b)[:4]
        return math.hypot(ax + atx * 0.5 * a.length - (bx - btx * 0.5 * b.length),
                          ay + aty * 0.5 * a.length - (by - bty * 0.5 * b.length))

    def _corbel_end(self, k, ss, sign):
        """Corbel end of open course k on one side (opening.py, step 6):
        (bond bricks released at that end, pieces [(s, length)], deviation
        from the surface edge as end_dev, - = into the opening).

        The end steps into the opening as far as allowed: up to
        end_max_cantilever past the end of course k - 1, and no further than
        corbel_reach[k] past the surface edge (the gap then left is about
        corbel_gap).  The end pieces come in fixed lengths, so to land close
        to that limit up to two of the outermost bond bricks may be released
        and the stretch re-laid: an optional half bat next to the bond, then
        full bricks out to the jamb (a cantilevered half bat does not
        balance), joints in [min_head, max_head].  Of the layouts whose
        pieces all bear (_bears: contact, balance, cantilever) the one whose
        end is furthest in wins (to 5 mm), then the fewest released bricks,
        then joints nearest head_joint.  If none bears: the bond as it is."""
        p, L = self.p, self.L
        lo_h, hi_h, hj = p["min_head"], p["max_head"], p["head_joint"]
        e = self.edges[k][1 if sign > 0 else 0]
        cap = cantilever_step(p)
        tip = self.course_tip(k - 1, sign, on=k)
        reach = self.corbel_reach.get(k, 0.0)
        limit = min(tip + cap, e + reach) if sign > 0 else max(tip - cap, e - reach)
        n = len(ss)

        def bond_edge(m):
            return (ss[n - 1 - m] if sign > 0 else ss[m]) + sign * 0.5 * L

        cands = [(-round(sign * bond_edge(0) / 5.0), 0, 0.0, 0, [], 0.0)]
        for m in range(0, min(2, (n - 1) // 2) + 1):
            gap = sign * (limit - bond_edge(m))
            for half in (0, 1):
                for nf in range(0, int(max(gap, 0.0) // (L + lo_h)) + 1):
                    lens = [0.5 * L] * half + [L] * nf
                    if not lens or sum(lens) + len(lens) * lo_h > gap + 1e-6:
                        continue
                    g = max(lo_h, min(hi_h, (gap - sum(lens)) / len(lens)))
                    tip_s = bond_edge(m) + sign * (sum(lens) + len(lens) * g)
                    cands.append((-round(sign * tip_s / 5.0), m, abs(g - hj), m, lens, g))
        cands.sort(key=lambda c: c[:3])
        for _key, _m, _dg, m, lens, g in cands:
            pcs = self._lay(bond_edge(m), sign, lens, g)
            if all(self._bears(k, s, ln, sign) for s, ln in pcs):
                tip_s = pcs[-1][0] + sign * 0.5 * pcs[-1][1] if pcs else bond_edge(m)
                return m, pcs, sign * (e - tip_s)
        return 0, [], sign * (e - bond_edge(0))

    def _bond_middle(self, k, ss, lo_h, hi_h, hj, allow_remove=True):
        """Middle bricks of a bond course: ss = brick centres over the joints
        below (arc positions, sorted).  Returns (centres, change).

        A course that grows (or shrinks) against the course below would put
        the growth into its head joints.  So the number of middle bricks is
        changed by `change` (+ inserted, - removed), the count whose mean
        head joint is closest to head_joint while staying >= min_head.  An
        inserted brick goes into the widest joint (centred in it); a removed
        brick is the one whose two joints are the tightest.  Then the centres
        are moved as little as possible (least squares, inserted bricks
        weighted less so the bond bricks stay over their joints) with every
        head joint in [min_head, max_head]: the fit of the middle bricks
        comes first, the bond gives way only around the changes.

        Head joints are the real gaps between the brick footprints: chord
        bricks on a curve lose joint on the concave side, so each joint's
        arc-length limits are shifted by its measured loss (re-measured
        after each solve).

        allow_remove=False keeps every bond brick (change >= 0): a short run
        whose joints are tight is spread instead (openings.py, where a run
        ends at a jamb and removing a brick would centre the rest between
        the joints below)."""
        L = self.L
        n0 = len(ss)
        if n0 < 2:
            return list(ss), 0

        def loss(sa, sb):
            """arc-length joint minus footprint joint between centres sa < sb"""
            return (sb - sa - L) - rect_gap(self.footprint(Brick(k, 0, sa, L)),
                                            self.footprint(Brick(k, 0, sb, L)))

        losses = [loss(a, b) for a, b in zip(ss, ss[1:])]
        c_mean = sum(losses) / len(losses)
        tot = sum(b - a - L for a, b in zip(ss, ss[1:]))
        best = None
        for m in range(-(n0 - 2) if allow_remove else 0, n0 + 1):
            nj = n0 - 1 + m
            mean = (tot - m * L) / nj - c_mean          # mean footprint joint
            key = (mean < lo_h - 1e-9, abs(mean - hj))
            if best is None or key < best[0]:
                best = (key, m)
        change = best[1]

        items = [[s, 1.0] for s in ss]           # [target centre, weight]
        W_NEW = 0.25
        for _ in range(max(change, 0)):
            gaps = [items[i + 1][0] - items[i][0] for i in range(len(items) - 1)]
            i = max(range(len(gaps)), key=lambda q: gaps[q])
            items.insert(i + 1, [0.5 * (items[i][0] + items[i + 1][0]), W_NEW])
        for _ in range(max(-change, 0)):
            n = len(items)
            j = min(range(1, n - 1), key=lambda q: items[q + 1][0] - items[q - 1][0])
            del items[j]

        n = len(items)
        if n == 1:
            return [float(items[0][0])], change
        import numpy as np
        from scipy.optimize import lsq_linear
        # x = (s_0, d_1 .. d_n-1), s_i = s_0 + d_1 + .. + d_i, d = L + arc joint
        A = np.tril(np.ones((n, n)))
        w = np.array([it[1] for it in items])
        t = np.array([it[0] for it in items])
        s = t.copy()
        for _ in range(4):
            c = np.array([loss(a, b) for a, b in zip(s, s[1:])])
            lb = np.r_[-np.inf, L + lo_h + c]
            ub = np.r_[np.inf, L + hi_h + c]
            res = lsq_linear(A * w[:, None], t * w, bounds=(lb, ub))
            s_new = A.dot(res.x)
            done = np.max(np.abs(s_new - s)) < 0.1
            s = s_new
            if done:
                break
        return [float(v) for v in s], change

    def place_ring_bond(self, k):
        """Place closed course k over the head joints of closed course k - 1
        (course k - 1 must be placed and settled): the running bond of
        place_bond, on a ring.

        Every joint of the ring below, including the one between its last
        and first brick, gets a full brick centred over it (the joint's
        midpoint projected onto course k's line).  A dome's rings shrink
        (or a flaring wall's grow), so their head joints close (or open)
        course by course: once they would leave [min_head, max_head], bricks
        are inserted or removed (_ring_middle) to bring the mean head joint
        back closest to head_joint, and
        the centres are moved as little as possible with every head joint in
        [min_head, max_head].  This replaces the evenly spaced ring shifted by
        offset_distance (place_course), which only keeps the bond when
        every ring has the same count.  There are no ends to fill.

        Head ring of an opening (k in self.ring_gap, course k - 1 open and
        corbelled until its gap is at most corbel_gap, opening.py): the same
        cyclic bond, with the gap between the last and the first brick of the
        open course below acting as one more joint.  The brick centred over
        it is the closing brick (self.closing[k]); it is held at the middle
        of the gap more firmly than the others are held over their joints.

        Records self.ring_change[k] (bricks inserted (+) / removed (-)).
        Returns False (and places nothing) if course k is not closed, course
        k - 1 is neither closed nor an opening's corbelled course, or the
        course below has fewer than three bricks."""
        L, path = self.L, self.paths[k]
        below = sorted(self.courses[k - 1], key=lambda b: b.s)
        over_gap = not self.paths[k - 1].closed
        if (not path.closed or len(below) < 3
                or (over_gap and k not in self.ring_gap)):
            return False
        ss = []
        for a, b in zip(below, below[1:] + below[:1]):
            ax, ay, atx, aty = self.pose(a)[:4]
            bx, by, btx, bty = self.pose(b)[:4]
            ea = (ax + atx * 0.5 * a.length, ay + aty * 0.5 * a.length)
            sb = (bx - btx * 0.5 * b.length, by - bty * 0.5 * b.length)
            ss.append(path.nearest((0.5 * (ea[0] + sb[0]), 0.5 * (ea[1] + sb[1])))[0])
        s_gap = ss[-1] if over_gap else None        # over the pair (last, first): the opening
        ss.sort()
        s, change = self._ring_middle(k, ss, heavy=s_gap)
        self.closing.pop(k, None)
        ln = path.length
        self.courses[k] = [Brick(k, i, v, L) for i, v in enumerate(sorted(x % ln for x in s))]
        if s_gap is not None:
            def off(b):
                d = (b.s - s_gap) % ln
                return min(d, ln - d)
            self.closing[k] = min(self.courses[k], key=off)
        self.counts[k] = len(s)
        self.steps[k] = ln / len(s)
        self.widened[k] = False
        self.ring_change[k] = change
        return True

    def _ring_middle(self, k, ss, heavy=None):
        """Brick centres of a ring bond: ss = centres over the joints below
        (arc positions on course k, sorted).  Returns (centres, change).
        heavy: the centre (one of ss) over an opening's gap: weighted
        W_CLOSE in the least move, and never the brick removed.

        As _bond_middle, on a ring: the count of the ring below while its
        mean head joint (the real gap between the brick footprints) stays in
        [min_head, max_head], else the count whose mean head joint is
        closest to head_joint (staying >= min_head); an inserted brick in the
        widest joint, a removed one where its two joints are the tightest,
        then the least move with every head joint, the one that closes the
        ring included, in [min_head, max_head].  The closing joint ties all
        centres together, which plain bounds cannot express, so every joint
        is a bounded unknown and their sum = the ring length is a row of
        weight TIE (met to well under 0.01 mm).  If the bounds cannot all be
        met, the least-squares compromise leaves a joint off and
        settle_counts' spacing repair takes over."""
        p, L = self.p, self.L
        lo_h, hi_h, hj = p["min_head"], p["max_head"], p["head_joint"]
        ln = self.paths[k].length
        n0 = len(ss)

        def loss(sa, sb):
            """arc-length joint minus footprint joint between centres sa < sb"""
            return (sb - sa - L) - rect_gap(self.footprint(Brick(k, 0, sa, L)),
                                            self.footprint(Brick(k, 0, sb, L)))

        def cyc_gaps(vals):
            return [vals[i + 1] - vals[i] for i in range(len(vals) - 1)] + [vals[0] + ln - vals[-1]]

        gaps = cyc_gaps(ss)
        c_mean = sum(loss(a, a + g) for a, g in zip(ss, gaps)) / n0

        def mean(n):
            return ln / n - L - c_mean                   # mean footprint joint

        if lo_h - 1e-9 <= mean(n0) <= hi_h + 1e-9:
            change = 0      # as the odd open courses: keep the count while it fits, so the
                            # bond is only disturbed where the ring really has to change
        else:
            best = min(range(3, 2 * n0 + 1), key=lambda n: (mean(n) < lo_h - 1e-9, abs(mean(n) - hj)))
            change = best - n0

        items = [[s, W_CLOSE if heavy is not None and s == heavy else 1.0] for s in ss]
        W_NEW = 0.25
        for _ in range(max(change, 0)):
            g = cyc_gaps([it[0] for it in items])
            i = max(range(len(g)), key=lambda q: g[q])
            items.insert(i + 1, [items[i][0] + 0.5 * g[i], W_NEW])   # may pass ln: kept unwrapped
        for _ in range(max(-change, 0)):
            n = len(items)
            vals = [it[0] for it in items]
            span = [(vals[(j + 1) % n] + (ln if j == n - 1 else 0.0))
                    - (vals[j - 1] - (ln if j == 0 else 0.0)) for j in range(n)]
            del items[min((j for j in range(n) if items[j][1] != W_CLOSE),
                          key=lambda j: span[j])]

        import numpy as np
        from scipy.optimize import lsq_linear
        n = len(items)
        t = np.array([it[0] for it in items])
        w = np.array([it[1] for it in items])
        # x = (s_0, d_1 .. d_n): s_i = s_0 + d_1 + .. + d_i, d = L + arc joint,
        # d_n the joint that closes the ring.  Rows: the weighted moves, then
        # one heavily weighted row d_1 + .. + d_n = ring length.
        A = np.zeros((n + 1, n + 1))
        A[:n, 0] = 1.0
        A[:n, 1:n] = np.tril(np.ones((n, n - 1)), -1)
        A[:n] *= w[:, None]
        A[n, 1:] = TIE
        b = np.r_[t * w, TIE * ln]
        s = t.copy()
        for _ in range(4):
            c = np.array([loss(s[i], s[i + 1]) for i in range(n - 1)] + [loss(s[-1], s[0] + ln)])
            lb = np.r_[-np.inf, L + lo_h + c]
            ub = np.r_[np.inf, L + hi_h + c]
            res = lsq_linear(A, b, bounds=(lb, ub))
            s_new = res.x[0] + np.r_[0.0, np.cumsum(res.x[1:n])]
            done = np.max(np.abs(s_new - s)) < 0.1
            s = s_new
            if done:
                break
        return [float(v) for v in s], change

    def corbel_bricks(self):
        """Bricks of the corbel courses that run past the surface edge into
        the opening by more than end_overrun."""
        tol = self.p["end_overrun"] + 1e-6
        out = set()
        for k in self.corbel:
            e0, e1 = self.edges[k]
            for b in self.courses[k]:
                if b.s - 0.5 * b.length < e0 - tol or b.s + 0.5 * b.length > e1 + tol:
                    out.add(b)
        return out

    def course_collides(self, k):
        """True if any two bricks of course k are closer than min_head
        (checks every pair: on tight curves non-neighbours can collide)."""
        row = self.courses[k]
        fps = [self.footprint(b) for b in row]
        for i in range(len(fps)):
            for j in range(i + 1, len(fps)):
                if rect_gap(fps[i], fps[j]) < self.p["min_head"] - 1e-6:
                    return True
        return False

    def head_joint(self, k):
        """Nominal (arc-length) head joint of course k as placed [mm]; on an
        open course, the joint between its middle bricks."""
        return self.steps[k] - self.L

    # -- poses ---------------------------------------------------------------
    def course_axes(self, b, s=None):
        """(tx, ty, nx, ny): the course direction at b (chord over the brick
        length) and its sideways normal.  s moves b along t, u along n."""
        s = b.s if s is None else s
        tx, ty = self.paths[b.k].tangent(s, 0.5 * b.length)
        return tx, ty, ty, -tx

    def pose(self, b, s=None, u=None, r=None):
        """(cx, cy, tx, ty, xx, xy): plan centre, run axis Y, overhang axis X.
        The axes are the course axes turned by the brick's rotation r."""
        s = b.s if s is None else s
        u = b.u if u is None else u
        r = b.r if r is None else r
        px, py = self.paths[b.k].point(s)
        tx, ty, nx, ny = self.course_axes(b, s)
        cx, cy = px + u * nx, py + u * ny
        if r:
            cr, sr = math.cos(r), math.sin(r)
            tx, ty = tx * cr - ty * sr, tx * sr + ty * cr
        return cx, cy, tx, ty, ty, -tx

    def footprint(self, b, s=None, u=None):
        cx, cy, tx, ty, xx, xy = self.pose(b, s, u)
        hl, hw = 0.5 * b.length, 0.5 * self.W
        return [
            (cx + tx * hl + xx * hw, cy + ty * hl + xy * hw),
            (cx + tx * hl - xx * hw, cy + ty * hl - xy * hw),
            (cx - tx * hl - xx * hw, cy - ty * hl - xy * hw),
            (cx - tx * hl + xx * hw, cy - ty * hl + xy * hw),
        ]

    def z_centre(self, k):
        return self.z_base + k * self.pitch + 0.5 * self.H

    def frame(self, b, fitted=False):
        s, u = (b.s0, b.u0) if fitted else (b.s, b.u)
        cx, cy, tx, ty, xx, xy = self.pose(b, s, u)
        return [[cx, cy, self.z_centre(b.k)], [xx, xy, 0.0], [tx, ty, 0.0]]

    def deviation(self, b):
        a = self.pose(b)
        f = self.pose(b, b.s0, b.u0)
        return math.hypot(a[0] - f[0], a[1] - f[1])

    def bricks(self):
        for row in self.courses:
            for b in row:
                yield b

    def drop(self, b, reason):
        """Remove brick b from its course (it keeps its (course, index) label;
        the other bricks keep theirs).  Recorded in self.dropped with its
        pose at the time."""
        self.courses[b.k].remove(b)
        b.status = "dropped"
        self.dropped.append((b, self.frame(b), reason))

    def move(self, b, s, u):
        if self.paths[b.k].closed:
            s = s % self.paths[b.k].length
        b.s, b.u = s, u
        if b.status != "flagged":
            b.status = "moved"

    # -- L0 measures ---------------------------------------------------------
    def supports(self, b, s=None, u=None):
        """[(brick below, overlap area, overlap centroid)] with area > 0."""
        if b.k == 0:
            return []
        cx, cy = self.pose(b, s, u)[:2]
        fp = self.footprint(b, s, u)
        reach = self.L + self.W
        out = []
        for c in self.courses[b.k - 1]:
            px, py = self.pose(c)[:2]
            if math.hypot(px - cx, py - cy) > reach:
                continue
            area, cen = overlap(fp, self.footprint(c))
            if area > 1e-6:
                out.append((c, area, cen))
        return out

    def overhang(self, b, s=None, u=None, sup=None):
        """Signed offset along the brick's X from the area-weighted centre of the
        bricks below it (None when nothing is below)."""
        sup = self.supports(b, s, u) if sup is None else sup
        tot = sum(a for _c, a, _cen in sup)
        if tot <= 0:
            return None
        sx = sum(self.pose(c)[0] * a for c, a, _cen in sup) / tot
        sy = sum(self.pose(c)[1] * a for c, a, _cen in sup) / tot
        cx, cy, _tx, _ty, xx, xy = self.pose(b, s, u)
        return (cx - sx) * xx + (cy - sy) * xy

    def balance(self, b, s=None, u=None):
        """How far b's centre lies inside its contact region with the course
        below [mm]: the smallest of its distances to the four ends of that
        region along b's own axes (Y along the course, X across the wall).
        The region spans all contact polygons together, so a brick bridging
        a joint is measured across both supports.  Negative = the centre is
        outside (the brick tips off on its own).  None for course 0 or a
        brick with no contact (the contact check fails then)."""
        ends = self.balance_ends(b, s, u)
        return min(ends.values()) if ends else None

    def balance_ends(self, b, s=None, u=None):
        """{'t+', 't-', 'x+', 'x-': distance from b's centre to that end of
        its contact region along its own axes [mm]}, or None (see balance)."""
        if b.k == 0:
            return None
        cx, cy, tx, ty, xx, xy = self.pose(b, s, u)
        fp = self.footprint(b, s, u)
        reach = self.L + self.W
        ts, xs = [], []
        for c in self.courses[b.k - 1]:
            px, py = self.pose(c)[:2]
            if math.hypot(px - cx, py - cy) > reach:
                continue
            for qx, qy in overlap_poly(fp, self.footprint(c)):
                ts.append((qx - cx) * tx + (qy - cy) * ty)
                xs.append((qx - cx) * xx + (qy - cy) * xy)
        if not ts:
            return None
        return {"t+": max(ts), "t-": -min(ts), "x+": max(xs), "x-": -min(xs)}

    def head_gaps(self, b, s=None, u=None):
        """[(other brick, clear gap)] for nearby bricks in the same course."""
        cx, cy = self.pose(b, s, u)[:2]
        fp = self.footprint(b, s, u)
        reach = self.L + self.W + self.p["max_head"]
        out = []
        for c in self.courses[b.k]:
            if c is b:
                continue
            px, py = self.pose(c)[:2]
            if math.hypot(px - cx, py - cy) > reach:
                continue
            out.append((c, rect_gap(fp, self.footprint(c))))
        return out

    def check(self, b, s=None, u=None):
        """L0 failures of one brick at (s, u): subset of
        {'contact', 'overhang', 'balance', 'collision'}."""
        p = self.p
        fails = set()
        if b.k > 0:
            sup = self.supports(b, s, u)
            tot = sum(a for _c, a, _cen in sup)
            if tot < p["min_contact"] * b.length * self.W:
                fails.add("contact")
            ov = self.overhang(b, s, u, sup)
            if ov is not None and abs(ov) > p["max_overhang"] + 1e-6:
                fails.add("overhang")
            bal = self.balance(b, s, u) if tot > 0 else None
            if bal is not None and bal < p["min_balance"] - 1e-6:
                fails.add("balance")
        for _c, gap in self.head_gaps(b, s, u):
            if gap < p["min_head"] - 1e-6:
                fails.add("collision")
                break
        return fails
