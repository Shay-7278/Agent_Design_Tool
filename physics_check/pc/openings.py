"""Opening-aware course placement and constrained L0/L1 repair.

Rectangles use a center fraction on each course and an arc-length width.
Lintels are ideal concealed supports with end bearing, never fixed upper bricks.
Their capacity is assumed, not designed by this program.  A lintel follows the
course line (a curved plate on a curved wall, as short straight segments), so
the bricks above bear on it wherever they sit over it.

Bond: a course with a course below is laid like the plain wall (Wall.place_bond):
a full brick centred over each head joint below inside the region, then each
region end is filled.  At a free end of the wall only whole and half bricks are
used (the leftover stays open at the wall end, as on the plain wall); at a jamb
the fill is exact and a cut piece, if one is needed, sits against the opening.

Closed (ring) walls: the fraction is measured from the course start (the
surface seam).  A course through the opening is one region running from one
jamb round the ring to the other; a full ring is one region whose single
closing joint sits over a brick centre of the course below, on the far side
from the opening.  Arc positions of a region may run past the course length;
bricks themselves keep s in [0, length) like the plain closed wall.
"""
import math
import time

from .wall import Wall, Brick
from .geom2d import Path2, overlap, overlap_poly, rect_gap, poly_signed_area
from .params import resolve_params, MM


def validate_openings(openings):
    if not isinstance(openings, list) or len(openings) > 1:
        raise ValueError("This version supports one rectangular opening; the document stores a list for future expansion.")
    out = []
    for raw in openings:
        required = {"id", "center_fraction", "width_mm", "height_mm", "sill_mm", "lintel", "bearing_mm", "allow_custom", "min_piece_mm"}
        if not isinstance(raw, dict) or set(raw) != required or not isinstance(raw["id"], str) or not raw["id"]:
            raise ValueError("Invalid opening fields")
        o = dict(raw)
        for name, lo, hi in (("center_fraction", 0, 1), ("width_mm", 50, 100000), ("height_mm", 50, 100000),
                             ("sill_mm", 0, 100000), ("bearing_mm", 50, 2000), ("min_piece_mm", 20, 190)):
            v = o[name]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError(f"{name} must be between {lo} and {hi}")
            o[name] = float(v)
        if type(o["lintel"]) is not bool or type(o["allow_custom"]) is not bool:
            raise ValueError("lintel and allow_custom must be boolean")
        out.append(o)
    return out


def effective_opening(o, p, n_courses):
    pitch = p["brickH"] + p["mortar_t"]
    low = int(math.floor(o["sill_mm"]/pitch + 1e-9))
    high = int(math.ceil((o["sill_mm"]+o["height_mm"])/pitch - 1e-9))
    needed = high + 1
    if needed > n_courses:
        raise ValueError(f"Opening needs a wall of at least {needed*pitch-p['mortar_t']:.0f} mm including head clearance; enlarge the wall or reduce the opening.")
    return {**o, "bottom_course": low, "head_course": high,
            "effective_sill_mm": low*pitch, "effective_head_mm": high*pitch,
            "effective_height_mm": (high-low)*pitch}


def fit_interval(lo, hi, k, p, allow_custom=True, minimum=50, below=None, wall_ends=(False, False)):
    """Fit the interval before instantiating bricks; prefer full/half pieces.

All interior pieces are full length. Custom pieces are confined to interval
ends.

below: sorted arc positions on this course of the head joints of the course
below (None or empty for course 0). With joints below, the layout is chosen
for the bond first: fewest straight joints (a joint within brickL/4 of a joint
below), then fewest custom pieces at a free wall end, then fewest custom
pieces, then the closest to a half bond. Without them, a course parity/phase
from s = 0 is used as the bond preference.

wall_ends: (start, end) True where the region ends at the free end of the
wall rather than at the opening; cut pieces are preferred at the opening.
"""
    span, L = hi-lo, p["brickL"]
    if span < minimum-1e-6 and abs(span-L/2)>1e-5:
        raise ValueError(f"Placement region {span:.1f} mm is shorter than the minimum piece {minimum:g} mm")
    below = sorted(below) if below else []
    best = None
    def offer(lens, gap):
        nonlocal best
        if any((x < minimum-1e-6 and abs(x-L/2)>1e-5) or x > L+1e-6 for x in lens): return
        if not p["min_head"]-1e-6 <= gap <= p["max_head"]+1e-6 and len(lens) > 1: return
        cut = [min(abs(x-L), abs(x-L/2)) > 1e-5 for x in lens]
        custom = sum(cut)
        if custom and not allow_custom: return
        end_cut = (wall_ends[0] and cut[0]) + (wall_ends[1] and cut[-1])
        cur, pieces, joints = lo, [], []
        for ln in lens:
            pieces.append((cur+ln/2, ln))
            cur += ln+gap
            joints.append(cur-gap/2)
        joints.pop()
        if below:
            # distance of each joint to the nearest joint below; a half bond
            # puts it (brickL + joint)/2 away, a straight joint near 0
            half = (L+gap)/2
            dist = [min(abs(j-t) for t in below) for j in joints]
            straight = sum(d < L/4 for d in dist)
            bond = sum(max(0., half-d) for d in dist)/len(dist) if dist else 0.
            score = (end_cut, straight, custom, bond, abs(gap-p["head_joint"]), sum(abs(x-L/2) < 1e-5 for x in lens))
        else:
            pitch = L+p["head_joint"]
            phase = (p["offset_distance"] if k % 2 else 0) + L/2
            bond = sum(abs((s-phase+pitch/2) % pitch-pitch/2) for s, _ in pieces)/len(pieces)
            score = (end_cut, 0, custom, bond, abs(gap-p["head_joint"]), sum(abs(x-L/2) < 1e-5 for x in lens))
        if best is None or score < best[0]: best = (score, pieces, gap)
    if allow_custom and below:
        # Bond-following layouts: a full brick centred over each joint below
        # (the plain wall's place_bond rule), full bricks at the same pitch
        # through the region, and a closer at each end of the region.  The
        # joint is tried across [min_head, max_head] so that a standard piece
        # can land at a free wall end.
        steps = 8
        gaps = [p["min_head"]+(p["max_head"]-p["min_head"])*i/steps for i in range(steps+1)]
        for gap in [p["head_joint"]]+gaps:
            pitch = L+gap
            for t in below:
                first = (t-L/2-lo-gap) % pitch   # length of the piece before the bond run
                # exact alignment, or the nearest legal first piece (a bond
                # brick slightly off centre beats a straight joint)
                options = {first, first+pitch, min(first, L), L/2}
                if 1e-6 < first < minimum: options |= {0., minimum}
                for a in sorted(options):
                    if a > L+1e-6 or (1e-6 < a < minimum-1e-6 and abs(a-L/2) > 1e-5): continue
                    if a < 1e-6:                  # bond brick flush with the region start
                        head = []
                        rest = span
                    else:
                        head = [a]
                        rest = span-a-gap
                    # mid full bricks, each followed by a joint, then a closer
                    # that ends exactly at the region end
                    m = int(rest/pitch)
                    for mid in (m, m-1):
                        tail = rest-mid*pitch
                        if mid >= 0 and tail > 1e-6:
                            offer(head+[L]*mid+[tail], gap)
    if span <= L+1e-6: offer([span], 0)
    for n in range(2, int(span/(L+p["min_head"]))+4):
        for a in (L, L/2):
            for b in (L, L/2):
                lens = [a]+[L]*(n-2)+[b]
                gap = (span-sum(lens))/(n-1)
                if p["min_head"]-1e-6 <= gap <= p["max_head"]+1e-6:
                    offer(lens, gap)
        if allow_custom:
            for gap in (p["head_joint"], p["min_head"], p["max_head"]):
                for a in (L, L/2):
                    remainder = span-(n-2)*L-a-(n-1)*gap
                    offer([a]+[L]*(n-2)+[remainder], gap)
                    offer([remainder]+[L]*(n-2)+[a], gap)
                end = (span-(n-2)*L-(n-1)*gap)/2
                offer([end]+[L]*(n-2)+[end], gap)
    if best is None:
        raise ValueError(f"Cannot fit region {span:.1f} mm with the allowed pieces/joints. Enable custom pieces, reduce minimum length, or adjust the opening.")
    return best[1], best[2]


class OpeningWall(Wall):
    preserve_regions = True

    def movable(self, b):
        return b.k > 0 and self.kinds[b] != "lintel"

    def cra_contacts(self, nodes):
        indices = {b: i for i, b in enumerate(nodes)}
        out = []
        for b in nodes:
            for c in self.support_candidates(b):
                if c not in indices: continue
                z = self.z_base + b.k*self.pitch - self.p["mortar_t"]/2
                if self.kinds[b] == "lintel" or self.kinds[c] == "lintel":
                    z = self.z_base + b.k*self.pitch
                for poly in self.contact_polygons(b, c):
                    out.append((indices[c], indices[b], [[x*MM, y*MM, z*MM] for x, y in poly]))
        return out

    def unwrap(self, k, s, ref):
        """Arc position s on course k as the value within half a ring of ref
        (closed courses); s itself on an open course."""
        path = self.paths[k]
        if not path.closed: return s
        return ref+((s-ref+path.length/2) % path.length)-path.length/2

    def region_positions(self, b, s=None, u=None):
        """Arc positions of b's footprint corners in its region's frame."""
        _, lo, hi = self.regions[b]
        return [self.unwrap(b.k, self.paths[b.k].nearest(q)[0], (lo+hi)/2) for q in self.footprint(b, s, u)]

    def boundary_margins(self, b, s=None, u=None):
        if self.kinds[b] == "lintel": return (0., 0.)
        if b.k in self.ring_courses: return (self.L, self.L)   # a full ring has no region ends
        _, lo, hi = self.regions[b]
        ss = self.region_positions(b, s, u)
        path = self.paths[b.k]
        # A free end of the wall is not an opening edge: whole and half bricks
        # there may reach past the surface edge on a curve, as on the plain wall.
        free_lo = not path.closed and lo <= 1e-6
        free_hi = not path.closed and hi >= path.length-1e-6
        return (self.L if free_lo else min(ss)-lo+1e-5), (self.L if free_hi else hi-max(ss)+1e-5)

    def hard_constraints_ok(self):
        return all(min(self.boundary_margins(b)) >= -1e-7 for b in self.bricks())

    def constraint_metrics(self, b, neighbors):
        """Exact signed L0 margins in mm, including opening and bearing limits."""
        p = self.p
        metrics = list(self.boundary_margins(b))
        if b.k > 0:
            sup = self.supports(b)
            if self.kinds[b] == "lintel":
                left, right, bearing = self.lintel_opening[b]
                mid = (left+right)/2
                for side in (lambda c: self.unwrap(c.k, c.s, mid) < left, lambda c: self.unwrap(c.k, c.s, mid) > right):
                    metrics.append(sum(a for c, a, _ in sup if side(c))/self.W-p["min_contact"]*bearing)
            else:
                metrics.append(sum(a for _, a, _ in sup)/self.W-p["min_contact"]*b.length)
                # the lintel is an ideal member (capacity, torsion assumed): only
                # its bearing on both jambs is checked, not its own overhang or balance
                ov = self.overhang(b, sup=sup)
                metrics.extend([p["max_overhang"]-(ov or 0), p["max_overhang"]+(ov or 0)])
                ends = self.balance_ends(b)
                metrics.extend([(ends[key] if ends else 0)-p["min_balance"] for key in ("t+", "t-", "x+", "x-")])
        for c in neighbors:
            metrics.append(rect_gap(self.footprint(b), self.footprint(c))-p["min_head"])
        return metrics

    def violation(self, b):
        neighbors = [c for c in self.courses[b.k] if c is not b and self.kinds[c] != "lintel"] if self.kinds[b] != "lintel" else []
        return sum(max(0., -v) for v in self.constraint_metrics(b, neighbors))

    def constraint_rows(self, R):
        """Linearize exact clipped contacts for the existing trust-region QP.

        The ordinary analytic rows assume uninterrupted courses. Finite
        differences here include the plate and disjoint masonry intervals.
        """
        rows = []
        for b in self.bricks():
            cx, cy = self.pose(b)[:2]
            reach = b.length + self.L + self.W + 2*R
            near = lambda c: math.hypot(self.pose(c)[0]-cx, self.pose(c)[1]-cy) <= reach
            neighbors = [c for c in self.courses[b.k] if c is not b and self.kinds[c] != "lintel" and near(c)] if self.kinds[b] != "lintel" else []
            deps = set([b]+neighbors+self.support_candidates(b))
            base = self.constraint_metrics(b, neighbors)
            co = [{} for _ in base]; rot = [{} for _ in base]
            for c in deps:
                if not self.movable(c) or (self.kinds[b] != "lintel" and not near(c)): continue
                for ax, h in (("s", .05), ("u", .05), ("r", 1e-4)):
                    if ax == "r" and self.p["max_rotation"] <= 0: continue
                    saved = getattr(c, ax)
                    try:
                        setattr(c, ax, saved+h); plus = self.constraint_metrics(b, neighbors)
                        setattr(c, ax, saved-h); minus = self.constraint_metrics(b, neighbors)
                    finally:
                        setattr(c, ax, saved)
                    for i, (vp, vm) in enumerate(zip(plus, minus)):
                        slope = (vp-vm)/(2*h)
                        if abs(slope) > 1e-9:
                            if ax == "r": rot[i][c] = slope
                            else: co[i][(c, ax)] = slope
            for i, val in enumerate(base):
                rows.append((co[i], val, 0., lambda d=rot[i]: d))
        return rows

    def __init__(self, paths, z_base, p, openings):
        self.opening_setup = True
        self.regions, self.kinds, self.lintel_opening = {}, {}, {}
        self.ring_courses = set()   # closed courses without the opening (one region, no ends)
        self._plates = {}           # lintel -> (pose key, plan segments)
        self.openings = [effective_opening(o, p, len(paths)) for o in validate_openings(openings)]
        super().__init__(paths, z_base, p, [1]*len(paths))
        self.opening_setup = False
        self.place_regions()

    def place_course(self, k, n, widen=False):
        # Base initialization must not place a continuous row across the opening.
        if self.opening_setup: return
        raise ValueError("Opening layouts must be regenerated by regions")

    def joints_below(self, k):
        """Head joints of course k - 1 as arc positions on course k: the
        midpoint between neighbouring brick ends, projected onto the course
        line (as Wall.place_bond).  The gap across the opening and the
        concealed lintel are not joints."""
        if k == 0: return []
        closed = self.paths[k-1].closed

        def order(c):
            _, lo, hi = self.regions[c]
            return self.unwrap(k-1, c.s, (lo+hi)/2)
        row = sorted([c for c in self.courses[k-1] if self.kinds[c] != "lintel"], key=order)
        pairs = list(zip(row, row[1:]))
        if closed and k-1 in self.ring_courses and len(row) > 2:
            pairs.append((row[-1], row[0]))     # the ring's closing joint
        out = []
        for c, d in pairs:
            if self.regions[c][0] != self.regions[d][0]: continue
            cx, cy, ctx, cty = self.pose(c)[:4]
            dx, dy, dtx, dty = self.pose(d)[:4]
            mid = ((cx+ctx*c.length/2+dx-dtx*d.length/2)/2, (cy+cty*c.length/2+dy-dty*d.length/2)/2)
            s = self.paths[k].nearest(mid)[0]
            if self.paths[k].closed or 1e-6 < s < self.paths[k].length-1e-6: out.append(s)
        return sorted(out)

    def fit_region(self, a, b, k, o, below=None):
        path = self.paths[k]
        ends = (False, False) if path.closed else (a <= 1e-6, b >= path.length-1e-6)   # free wall ends
        if path.closed and below:
            # joints below in this region's frame, plus one ring either side
            # so distances near the region ends see the joints across them
            below = sorted(self.unwrap(k, t, (a+b)/2)+d for t in below for d in (-path.length, 0., path.length))
        """fit_interval spaces pieces by arc length along the course line; on
        the inside of a curve the real gap between the rectangular footprints
        is smaller.  Refit with a larger minimum joint until the real gaps
        reach min_head (as the plain bond layout measures them)."""
        p = dict(self.p)
        best = None
        for _ in range(6):
            try:
                pieces, gap = fit_interval(a, b, k, p, o["allow_custom"], o["min_piece_mm"], below, ends)
            except ValueError:
                if best is None:
                    raise
                break
            feet = [self.footprint(Brick(k, -1, s, ln)) for s, ln in pieces]
            real = min([rect_gap(f, g) for f, g in zip(feet, feet[1:])] or [float("inf")])
            short = self.p["min_head"] - real
            # no cut piece at a free wall end comes first (L0 repair can open a
            # tight joint, nothing fixes a cut piece at the wall end)
            cut = lambda x: min(abs(x-self.L), abs(x-self.L/2)) > 1e-5
            end_cut = (ends[0] and cut(pieces[0][1])) + (ends[1] and cut(pieces[-1][1]))
            key = (end_cut, max(short, 0.))
            if best is None or key < best[0]:
                best = (key, pieces, gap)
            if short <= 1e-6:
                break
            # Rings lose several mm of joint on the inside face of every
            # brick: step from the joint the layout used, not from min_head,
            # or six refits run out before the joints open up.
            p["min_head"] = (max(p["min_head"], gap) if path.closed else p["min_head"]) + short + 0.5
            p["head_joint"] = max(p["head_joint"], p["min_head"])
            p["max_head"] = max(p["max_head"], p["min_head"])
        return best[1], best[2]

    def bond_region(self, a, b, k, o, below):
        """Region [a, b] of course k laid like the plain wall's running bond
        (Wall.place_bond): a full brick centred over each head joint of the
        course below that falls inside the region (Wall._bond_middle sets the
        joints, adding or removing a brick where the course grows or shrinks,
        e.g. over the opening), then each end is filled by fill_end and each
        span between runs by fill_span.  The bond bricks nearest an end or a
        span may move off their joint by up to bond_shift so the end closes
        with whole or half bricks (_best_end, _best_span); two joints below
        closer than a brick (either side of a half brick) carry one bond
        brick.  Returns (pieces [(s, length)], mean joint) or None (no joint
        below inside the region, or an end that cannot be filled)."""
        path, p, L = self.paths[k], self.p, self.L
        free = (False, False) if path.closed else (a <= 1e-6, b >= path.length-1e-6)
        if path.closed:
            below = [self.unwrap(k, t, (a+b)/2)+d for t in below for d in (-path.length, 0., path.length)]
        ts = sorted(t for t in below if a-1e-6 <= t-L/2 and t+L/2 <= b+1e-6)
        if not ts: return None
        # Two joints either side of a half brick below (about half a brick
        # plus a joint apart) cannot both carry a centred brick: bond over
        # the one that leaves the spacing to its neighbours nearest a brick +
        # joint.  (Joints round a whole brick can be closer than a brick +
        # min_head in arc length on a curve, and keep their bond bricks.)
        pitch, i = L+p["head_joint"], 0
        while i < len(ts)-1:
            if ts[i+1]-ts[i] < 0.75*L:
                def cost(keep):
                    nb = [t for t in (ts[i-1] if i > 0 else None, ts[i+2] if i+2 < len(ts) else None) if t is not None]
                    return sum((abs(keep-t)-pitch*round(abs(keep-t)/pitch))**2 for t in nb)
                drop = i if cost(ts[i+1]) < cost(ts[i]) else i+1
                del ts[drop]
            else:
                i += 1
        # Runs of joints below, split where they stop for more than two bricks
        # (over the opening, for the course above it): each run is bonded on
        # its own and the span between runs is filled by fill_span, so the
        # bond bricks are not dragged off their joints to fit whole bricks.
        runs, run = [], [ts[0]]
        for t in ts[1:]:
            if t-run[-1] > 2*(L+p["max_head"]):
                runs.append(run)
                run = []
            run.append(t)
        runs.append(run)
        bonded = []
        for run in runs:
            # a hair over min_head: the joint fit converges to its bound within ~0.01 mm
            ss, _ = self._bond_middle(k, run, p["min_head"]+.1, p["max_head"], p["head_joint"], allow_remove=False)
            # the joint fit may push an end brick past the region
            ss = [[t, L] for t in ss if a-1e-6 <= t-L/2 and t+L/2 <= b+1e-6]
            if ss: bonded.append(ss)
        if not bonded: return None
        # Ends first, then the spans between runs; each may move the bond
        # bricks at its end of a run (bond_shift), never the outermost brick
        # of a run end already settled.
        fills = []
        if len(bonded) == 1:
            # both ends of one run share the slack of its joints
            best = self._best_ends(k, bonded[0], a, b, free, o, below)
            if best is None: return None
            bonded[0] = best[0]
            fills += best[1]+best[2]
        else:
            for bound, sign, is_free in ((a, -1, free[0]), (b, 1, free[1])):
                ri = 0 if sign < 0 else len(bonded)-1
                best = self._best_end(k, bonded[ri], bound, sign, is_free, o, below)
                if best is None: return None
                bonded[ri], pieces = best
                fills += pieces
        for i in range(len(bonded)-1):
            best = self._best_span(k, bonded[i], bonded[i+1], below, o)
            if best is None: return None
            bonded[i], bonded[i+1], pieces = best
            fills += pieces
        middle = [m for ss in bonded for m in ss]
        pieces = sorted([(t, ln) for t, ln in middle]+fills)
        joints = [t2-l2/2-(t1+l1/2) for (t1, l1), (t2, l2) in zip(pieces, pieces[1:])]
        return pieces, (sum(joints)/len(joints) if joints else p["head_joint"])

    def _shifts(self, step):
        """Trial moves of a run end [mm]: 0, then outward in both directions
        up to bond_shift."""
        cap = max(0., self.p.get("bond_shift", 0.))
        out = [0.]
        n = int(cap/step+1e-9)
        for i in range(1, n+1):
            out += [-i*step, i*step]
        return out

    def _shift_run(self, k, run, side, d, settled=0):
        """Copy of a bond run (list of [s, length], sorted) with the brick at
        its side end (-1 = start, +1 = end) moved along the course by d [mm].
        The bricks inward from it are pushed (or pulled) along only as far as
        needed to keep each joint in [min_head, max_head] (real gap between
        the footprints), so no brick moves more than d.  The `settled` bricks
        at the other end never move.  None if they would have to."""
        out = [list(m) for m in run]
        if abs(d) < 1e-9: return out
        movable = len(out)-settled
        if movable <= 0: return None
        order = list(range(len(out))) if side < 0 else list(range(len(out)-1, -1, -1))
        lo, hi = self.p["min_head"], self.p["max_head"]
        out[order[0]][0] += d

        def gap(i, j):
            return rect_gap(self.footprint(Brick(k, -1, out[i][0], out[i][1])),
                            self.footprint(Brick(k, -1, out[j][0], out[j][1])))
        for n in range(1, len(order)):
            i, j = order[n-1], order[n]
            moved = False
            for _ in range(6):
                g = gap(i, j)
                if g < lo+.05: delta = -side*(lo+.1-g)       # push inward
                elif g > hi: delta = side*(g-hi+.05)        # pull outward
                else: break
                if n >= movable: return None
                out[j][0] += delta
                moved = True
            g = gap(i, j)
            if not lo-1e-6 <= g <= hi+.1: return None
            if not moved: break
        return out

    def _count_cut(self, pieces):
        L = self.L
        return sum(min(abs(ln-L), abs(ln-L/2)) > 1e-5 for _, ln in pieces)

    def _seq_joints(self, seq):
        seq = sorted(seq)
        return [(t1+l1/2+t2-l2/2)/2 for (t1, l1), (t2, l2) in zip(seq, seq[1:])]

    def _end_options(self, k, run, bound, sign, free, o, below, settled=0):
        """Ways to fill one end of a bond run (fill_end): the run's end brick
        moved by up to bond_shift (_shift_run) and, at a jamb, the run without
        its outermost brick (its space filled instead).  Returns a list of
        (penalty, drop, d, run, end pieces).

        Penalty (lower is better): 100 per stacked joint near this end, at a
        jamb 30 per cut piece (a trimmed bond brick, or one left over the
        opening for the boundary fit to shorten, counts) and 5 for leaving
        out the outermost bond brick; at a free wall end 40 per quarter brick
        left open at the edge and 10 if the course end is more than 20 mm from
        it; 0.2 per mm moved."""
        p, L = self.p, self.L
        out = []
        drops = (0,) if free or len(run)-settled < 2 else (0, 1)
        for drop in drops:
            base = run if not drop else (run[1:] if sign < 0 else run[:-1])
            for d in self._shifts(1.):
                r = self._shift_run(k, base, sign, d, settled)
                if r is None: continue
                outer = r[0] if sign < 0 else r[-1]
                gap = (bound-(outer[0]+sign*outer[1]/2))*sign
                if gap < -(p["end_overrun"] if free else 0.)-1e-6: continue
                fill, clear = None, 0.
                if not free:
                    clear = self._corner_clear(k, outer, sign, bound)
                    # a moved brick's corners must stay off the opening
                    if abs(d) > 1e-9 and clear < -1e-6: continue
                    # flush: its nearest corner within min_head of the jamb
                    # (on a curve the centre line is then still short of it)
                    if -1e-6 <= clear <= p["min_head"]: fill = ([], None)
                if fill is None:
                    fill = self.fill_end(k, tuple(outer), bound, sign, free, o, below)
                if fill is None: continue
                pieces, trim = fill
                if trim is not None:
                    if outer[1] < L-1e-5: continue     # cut from both sides
                    outer[0] += sign*(trim-outer[1])/2   # inner end stays
                    outer[1] = trim
                near = r[:4] if sign < 0 else r[-4:]    # joints near this end
                seq = [tuple(m) for m in near]+list(pieces)
                pen = 100.*self._straight(self._seq_joints(seq), below)+.2*abs(d)
                if free:
                    last = max(seq, key=lambda q: sign*(q[0]+sign*q[1]/2))
                    left = (bound-(last[0]+sign*last[1]/2))*sign
                    pen += 40.*int(max(left, 0.)/(L/4))+10.*(left > 20.)+.01*max(left, 0.)
                else:
                    cross = not pieces and trim is None and clear < -1e-6
                    pen += 30.*(self._count_cut(seq)+cross)+5.*drop
                out.append((pen, drop, d, r, list(pieces)))
        return out

    def _best_end(self, k, run, bound, sign, free, o, below, settled=0):
        """Best single end fill (_end_options): (run, end pieces) or None."""
        opts = self._end_options(k, run, bound, sign, free, o, below, settled)
        if not opts: return None
        best = min(opts, key=lambda q: q[0])
        return best[3], best[4]

    def _best_ends(self, k, run, a, b, free, o, below):
        """Both ends of a single bond run, one after the other: the first end
        takes its best fill (_end_options), the second is filled on the run
        as moved by the first, without moving the first end's outer brick.
        Both orders are tried and the lower total penalty wins (on a short
        run the end filled first uses up the slack of the joints).  Returns
        (run, start pieces, end pieces) or None."""
        best = None
        for first in (-1, 1):
            ends = {-1: (a, free[0]), 1: (b, free[1])}
            bound, is_free = ends[first]
            opts = self._end_options(k, run, bound, first, is_free, o, below)
            if not opts: continue
            p1, _, _, r1, pcs1 = min(opts, key=lambda q: q[0])
            bound, is_free = ends[-first]
            opts = self._end_options(k, r1, bound, -first, is_free, o, below, settled=1)
            if not opts: continue
            p2, _, _, r2, pcs2 = min(opts, key=lambda q: q[0])
            if best is None or p1+p2 < best[0]:
                best = (p1+p2, r2, pcs1 if first < 0 else pcs2, pcs2 if first < 0 else pcs1)
        return None if best is None else best[1:]

    def _best_span(self, k, left_run, right_run, below, o):
        """Fill the span between two bond runs (fill_span, e.g. over the
        opening on the head course), trying the facing end bricks of both runs
        moved by up to bond_shift (one side, the other, or both apart).  The
        runs' outer bricks (the course ends) stay.  Fewest stacked joints,
        then fewest cut pieces, then the smallest move.  Returns (left run,
        right run, span pieces) or None."""
        best = None
        moves = []
        for d in self._shifts(2.5):
            moves += [(d, 0.), (0., d), (d, -d)]
        seen = set()
        for dl, dr in moves:
            if (dl, dr) in seen: continue
            seen.add((dl, dr))
            lr = self._shift_run(k, left_run, 1, dl, 1)
            rr = self._shift_run(k, right_run, -1, dr, 1)
            if lr is None or rr is None: continue
            span = self.fill_span(k, tuple(lr[-1]), tuple(rr[0]), below, o["allow_custom"])
            if span is None: continue
            seq = [tuple(lr[-1])]+list(span)+[tuple(rr[0])]
            key = (self._straight(self._seq_joints(seq), below), self._count_cut(span), abs(dl)+abs(dr))
            if best is None or key < best[0]:
                best = (key, lr, rr, list(span))
            if key[:2] == (0, 0) and abs(dl)+abs(dr) < 1e-9: break
        return None if best is None else best[1:]

    def free_start_region(self, a, b, k, o):
        """Region [a, b] of course k with nothing below (course 0) and a free
        wall end: packed from that end, whole bricks first, whole and half
        bricks only at the wall ends; a jamb at the other end is met exactly
        (cut piece against the opening).  None if neither end is free."""
        path = self.paths[k]
        if path.closed: return None
        free = (a <= 1e-6, b >= path.length-1e-6)
        if not any(free): return None
        start, bound, sign = (a, b, 1) if free[0] else (b, a, -1)
        fill = self.fill_end(k, None, bound, sign, free[0] and free[1], o, [], edge=start)
        if fill is None or not fill[0]: return None
        pieces = sorted(fill[0])
        joints = [t2-l2/2-(t1+l1/2) for (t1, l1), (t2, l2) in zip(pieces, pieces[1:])]
        return pieces, (sum(joints)/len(joints) if joints else self.p["head_joint"])

    def _pack(self, k, prev, edge, sign, lens, joint):
        """Lay pieces outward from edge (sign -1 = towards s = 0), each joint
        sized so the real gap between the footprints is `joint` (on a curve
        the arc joint is wider on the inside face).  prev = (s, length) of
        the piece already at edge, or None (the first piece starts flush at
        edge).  Returns ([(s, length)], outer end)."""
        out, cur = [], edge
        for ln in lens:
            if prev is None:
                s = cur+sign*ln/2
            else:
                j = joint
                for _ in range(4):
                    s = cur+sign*(j+ln/2)
                    real = rect_gap(self.footprint(Brick(k, -1, prev[0], prev[1])), self.footprint(Brick(k, -1, s, ln)))
                    if abs(real-joint) < .02: break
                    j += joint-real
            out.append((s, ln))
            prev, cur = (s, ln), s+sign*ln/2
        return out, cur

    def fill_span(self, k, left, right, below, allow_cut=True):
        """Pieces between two bonded runs (left, right = (s, length) of the
        facing bricks), e.g. over the opening on the course above it: whole
        bricks, with a whole or half brick in the middle when joints in
        [min_head, max_head] allow it, else one cut piece (>= 50 mm) in the
        middle of the span (allow_cut).  Joints are sized by their real gap.
        None if nothing fits."""
        p, L = self.p, self.L
        lo_h, hi_h, hj = p["min_head"]+.05, p["max_head"], p["head_joint"]
        edge, bound = left[0]+left[1]/2, right[0]-right[1]/2
        gap = bound-edge
        if gap < 2*lo_h: return None
        cands = []
        for n in range(int(gap/L)+1, -1, -1):
            for mid in (("cut",) if allow_cut else ())+(L, L/2, None):
                # n whole bricks with a middle piece (cut to fit, whole, half,
                # or none); the real-gap joints on a curve take more arc
                # length than head_joint, so pack, measure the mismatch at the
                # far run and correct the cut piece or the joints
                lens = [L]*n
                if mid == "cut":
                    lens.insert(n//2, max(50., min(L, gap-n*L-(n+2)*hj)))
                elif mid is not None:
                    lens.insert(n//2, mid)
                if not lens: continue
                g = hj
                for _ in range(8):
                    pcs, cur = self._pack(k, left, edge, 1, lens, g)
                    last = pcs[-1]
                    miss = rect_gap(self.footprint(Brick(k, -1, last[0], last[1])), self.footprint(Brick(k, -1, right[0], right[1])))-g
                    if abs(miss) < .05: break
                    if mid == "cut":
                        lens[n//2] += miss
                        if not 0 < lens[n//2] < 2*L: break
                    else:
                        g += miss/(len(lens)+1)
                        if not -L < g < 2*L: break
                if abs(miss) >= .05 or not lo_h-.1 <= g <= hi_h+.1: continue
                if any(ln < 50-1e-6 or ln > L+1e-6 for ln in lens): continue
                seq = [left]+pcs+[right]
                js = [(t1+l1/2+t2-l2/2)/2 for (t1, l1), (t2, l2) in zip(seq, seq[1:])]
                cut = sum(min(abs(ln-L), abs(ln-L/2)) > 1e-5 for ln in lens)
                cands.append(((self._straight(js, below), cut, abs(g-hj)), pcs))
        return min(cands, key=lambda c: c[0])[1] if cands else None

    def _fit_closer(self, k, inner, sign, c, bound):
        """(s, length) of a closer whose inner end is at arc position inner,
        shortened until no corner of its footprint passes the jamb at bound
        (on a curved course the end face is not along the course normal)."""
        path = self.paths[k]
        for _ in range(4):
            t = inner+sign*c/2
            pos = [self.unwrap(k, path.nearest(q)[0], t) for q in self.footprint(Brick(k, -1, t, c))]
            over = max((x-bound)*sign for x in pos)
            if over <= 1e-6: break
            c -= over+.01
        return inner+sign*c/2, c

    def _corner_clear(self, k, piece, sign, bound):
        """Smallest distance [arc mm] from a corner of piece = (s, length) to
        the region bound at its sign end (negative: past the bound)."""
        path = self.paths[k]
        pos = [self.unwrap(k, path.nearest(q)[0], piece[0]) for q in self.footprint(Brick(k, -1, piece[0], piece[1]))]
        return min((bound-x)*sign for x in pos)

    def _closer_ok(self, closer, o):
        return o["min_piece_mm"]-1e-6 <= closer[1] <= self.L+1e-6

    def _straight(self, joints, below):
        """Joints within a quarter brick of a joint below (stacked joints)."""
        return sum(1 for j in joints if any(abs(j-t) < self.L/4 for t in below))

    def fill_end(self, k, prev, bound, sign, free, o, below, edge=None):
        """Pieces from the outermost bond brick prev = (s, length) to the
        region bound, packed outward (sign -1 = towards s = 0).  edge: start
        flush there instead (prev None, course 0).  Every joint is sized by its
        real gap (_pack).

        free (a free end of the wall): whole and half bricks only, as the
        plain wall's end fill: full bricks while one fits, then a half bat;
        joints at head_joint, or tighter down to min_head if that fits more;
        the leftover stays open at the wall end.  With end_support each piece
        must bear on the course below by itself, else the fill is cut back
        (full -> half, or left out).

        jamb: filled exactly, so the course meets the opening edge, with
        whole bricks and a closer against the opening: a whole or half brick
        if joints in [min_head, max_head] allow it, else a cut piece (>=
        min_piece_mm).  If even the shortest closer does not fit, the
        outermost bond brick is cut and a half brick goes against the
        opening (trim).  Of the layouts that fit, the one with the fewest
        stacked joints over the course below wins, then the fewest cut
        pieces, then joints closest to head_joint.

        Returns (pieces [(s, length)], trim length of prev or None), or None."""
        p, L = self.p, self.L
        lo_h, hi_h, hj = p["min_head"]+.05, p["max_head"], p["head_joint"]
        if edge is None:
            edge = prev[0]+sign*prev[1]/2
        gap = (bound-edge)*sign
        if gap <= (1e-6 if free else p["min_head"]): return [], None   # (near) flush with the jamb
        tol = p["end_overrun"]+1e-6

        def fits(cur):
            return (bound-cur)*sign >= -tol

        def joints(pcs):
            seq = ([prev] if prev else [])+list(pcs)
            seq = sorted(seq)
            return [(t1+l1/2+t2-l2/2)/2 for (t1, l1), (t2, l2) in zip(seq, seq[1:])]

        if free:
            best = None
            for g in (hj, (hj+lo_h)/2, lo_h):
                lens = []
                for ln in (L, L/2):
                    while fits(self._pack(k, prev, edge, sign, lens+[ln], g)[1]):
                        lens.append(ln)
                        if ln == L/2: break
                key = (-sum(lens), -g)
                if best is None or key < best[0]: best = (key, lens, g)
            lens, g = best[1], best[2]
            cands = [lens]
            if p["end_support"] and k > 0:
                for n in range(len(lens), -1, -1):
                    if n < len(lens): cands.append(lens[:n])
                    if n and lens[n-1] == L: cands.append(lens[:n-1]+[L/2])
            for c in cands:
                pcs = self._pack(k, prev, edge, sign, c, g)[0]
                if not p["end_support"] or k == 0 or all(self._bears(k, t, ln, sign) for t, ln in pcs):
                    return pcs, None
            return [], None

        cands = []
        for n in range(int(gap/(L+lo_h))+1, -1, -1):
            for extra in ([], [L/2]):
                lens = [L]*n+extra
                pcs, cur = self._pack(k, prev, edge, sign, lens, hj)
                if lens and not fits(cur): continue
                # closer from cur to the bound
                if prev is None and not lens:
                    closer = self._fit_closer(k, edge, sign, gap, bound)
                    c = closer[1]
                else:
                    last = pcs[-1] if pcs else prev
                    j, c = hj, None
                    for _ in range(4):
                        c = (bound-cur)*sign-j
                        if c <= 0: break
                        t = cur+sign*(j+c/2)
                        real = rect_gap(self.footprint(Brick(k, -1, last[0], last[1])), self.footprint(Brick(k, -1, t, c)))
                        if abs(real-hj) < .02: break
                        j += hj-real
                    if c is None or c <= 0: continue
                    closer = self._fit_closer(k, cur+sign*j, sign, c, bound)
                    c = closer[1]
                if o["min_piece_mm"]-1e-9 <= c <= L+1e-9:
                    std = min(abs(c-L), abs(c-L/2)) < 1e-5
                    if std or o["allow_custom"]:
                        cands.append((pcs+[closer], 0 if std else 1, 0.))
                # a whole or half closer by evening out the joints
                nj = len(lens)+(0 if prev is None and not lens else 1)
                for cs in (L, L/2):
                    if not nj: continue
                    d = (c-cs)/nj
                    if lo_h-hj-1e-9 <= d <= hi_h-hj+1e-9 and abs(c-cs) > 1e-5:
                        q, end = self._pack(k, prev, edge, sign, lens+[cs], hj+d)
                        if abs((bound-end)*sign) <= 1.:
                            # keep it only if its corners stay off the opening
                            t, cc = self._fit_closer(k, end-sign*cs, sign, cs, bound)
                            if abs(cc-cs) < 1e-5:
                                cands.append((q, 0, abs(d)))
        if cands:
            best = min(cands, key=lambda cd: (self._straight(joints(cd[0]), below), cd[1], sum(ln < L-1e-5 for _, ln in cd[0]), cd[2]))
            return best[0], None
        if prev is None or not o["allow_custom"]: return None
        # gap shorter than a joint plus the shortest closer: the outermost bond
        # brick is shortened (its inner end stays) and a closer goes against
        # the opening.  The joint between them is placed clear of the joints
        # below if it can be (a half brick puts it right over one: the bond
        # brick is centred on a joint below); whole or half pieces are
        # preferred, else two cut pieces at the jamb.
        inner = prev[0]-sign*prev[1]/2
        options = [L/2]+[o["min_piece_mm"]+2.5*i for i in range(int((prev[1]-o["min_piece_mm"])/2.5)+1)]
        best = None
        for trim in options:
            if trim > prev[1]+1e-9: continue
            new_prev = (inner+sign*trim/2, trim)
            new_edge = inner+sign*trim
            j, c = hj, None
            for _ in range(4):
                c = (bound-new_edge)*sign-j
                if c < o["min_piece_mm"]-1e-9: break
                t = new_edge+sign*(j+c/2)
                real = rect_gap(self.footprint(Brick(k, -1, new_prev[0], trim)), self.footprint(Brick(k, -1, t, c)))
                if abs(real-hj) < .02: break
                j += hj-real
            if c is None or c < o["min_piece_mm"]-1e-9 or c > L+1e-9: continue
            closer = self._fit_closer(k, new_edge+sign*j, sign, c, bound)
            if not self._closer_ok(closer, o): continue
            joint = new_edge+sign*j/2
            near = min([abs(joint-t) for t in below] or [L])
            cut = (abs(trim-L/2) > 1e-5)+(min(abs(closer[1]-L), abs(closer[1]-L/2)) > 1e-5)
            key = (near < L/4, cut, -near)
            if best is None or key < best[0]: best = (key, closer, trim)
        if best is None: return None
        return [best[1]], best[2]

    def _bears(self, k, s, ln, sign):
        """An end piece at s rests on course k - 1 by itself (as the plain
        wall's end_support rule: contact, balance, end_max_cantilever)."""
        p = self.p
        b = Brick(k, -1, s, ln)
        self.kinds[b] = "full"
        try:
            sup = self.supports(b)
            if sum(a for _c, a, _cen in sup) < p["min_contact"]*ln*self.W: return False
            ends = self.balance_ends(b)
            if ends is None or min(ends.values()) < p["min_balance"]-1e-6: return False
            cap = p["end_max_cantilever"]
            return cap <= 0 or ln/2-ends["t+" if sign > 0 else "t-"] <= cap+1e-6
        finally:
            del self.kinds[b]

    def nudge_inside(self, b, lo, hi, centre):
        """Last resort of the boundary fit, for a piece that cannot be cut
        short enough (already the minimum piece): move it along the course
        until its footprint is inside [lo, hi], by at most max_head and only
        if every head joint around it stays >= min_head.  True if it worked
        (b moved); False leaves b at centre."""
        path = self.paths[b.k]

        def place(s):
            b.s = b.s0 = b.st = s % path.length if path.closed else s
        s = centre
        for _ in range(4):
            m_lo, m_hi = self.boundary_margins(b)
            if m_lo >= 0 and m_hi >= 0: break
            s += -m_lo+.01 if m_lo < m_hi else m_hi-.01
            place(s)
        ok = (min(self.boundary_margins(b)) >= 0 and abs(s-centre) <= self.p["max_head"]
              and all(g >= self.p["min_head"]-1e-6 for _, g in self.head_gaps(b)))
        if not ok: place(centre)
        return ok

    def ring_region(self, k, center, below):
        """(start, end) of full closed course k as one region: its closing
        joint (head_joint wide between the brick footprints, measured like
        every other joint) sits over a brick centre of the course below
        (midway between two joints below), the one nearest the far side of
        the ring from the opening centre."""
        path = self.paths[k]
        back = center+path.length/2
        if len(below) > 1:
            ring = sorted(below)
            mids = [(t+u)/2 for t, u in zip(ring, ring[1:])]+[(ring[-1]+ring[0]+path.length)/2]
            seam = min((self.unwrap(k, m, back) for m in mids), key=lambda m: abs(m-back))
        else:
            seam = back
        # arc-length joint whose real (inside-face) gap is head_joint
        hj, half = self.p["head_joint"], self.L/2
        g = hj
        for _ in range(4):
            real = rect_gap(self.footprint(Brick(k, -1, seam-g/2-half, self.L)),
                            self.footprint(Brick(k, -1, seam+g/2+half, self.L)))
            if real >= hj-.01: break
            g += hj-real
        return seam+g/2, seam+path.length-g/2

    def place_regions(self):
        o = self.openings[0]
        for k, path in enumerate(self.paths):
            center = o["center_fraction"]*path.length
            lo, hi = center-o["width_mm"]/2, center+o["width_mm"]/2
            clearance = o["bearing_mm"]+self.p["min_head"] if o["lintel"] else o["min_piece_mm"]
            if path.closed:
                if path.length-o["width_mm"] < 2*clearance:
                    raise ValueError(f"Opening does not leave enough jamb/bearing width round ring course {k}")
            elif lo < clearance or path.length-hi < clearance:
                raise ValueError(f"Opening does not leave enough jamb/bearing width on course {k}")
            below = self.joints_below(k)
            available = [(0., path.length)]
            lintel = None
            if o["bottom_course"] <= k < o["head_course"]:
                available = [(hi, lo+path.length)] if path.closed else [(0., lo), (hi, path.length)]
            elif path.closed:
                available = [self.ring_region(k, center, below)]
                self.ring_courses.add(k)
            if k == o["head_course"] and o["lintel"]:
                a, b = lo-o["bearing_mm"], hi+o["bearing_mm"]
                lintel = (a, b)
            self.courses[k] = []
            gaps = []
            for region, (a, b) in enumerate(available):
                if k in self.ring_courses: bonded = None
                elif below: bonded = self.bond_region(a, b, k, o, below)
                else: bonded = self.free_start_region(a, b, k, o)
                pieces, gap = bonded or self.fit_region(a, b, k, o, below)
                gaps.append(gap)
                for s, length in pieces:
                    if path.closed: s %= path.length
                    brick = Brick(k, len(self.courses[k]), s, length)
                    self.courses[k].append(brick)
                    self.regions[brick] = (region, a, b)
                    self.kinds[brick] = "full" if abs(length-self.L)<1e-5 else "half" if abs(length-self.L/2)<1e-5 else "custom"
            if lintel:
                a, b = lintel
                brick = Brick(k, len(self.courses[k]), ((a+b)/2) % path.length if path.closed else (a+b)/2, b-a)
                self.courses[k].append(brick)
                self.regions[brick] = (-1, a, b)
                self.kinds[brick] = "lintel"
                self.lintel_opening[brick] = (lo, hi, o["bearing_mm"])
                brick.notes.append("Hidden, massless ideal lintel; capacity and deflection assumed; installed before head-course masonry.")
            self.counts[k] = len(self.courses[k])
            self.steps[k] = self.L + sum(gaps)/len(gaps)
        self.boundary_adjustments = []
        for b in self.bricks():
            if self.kinds[b] == "lintel": continue
            if b.k in self.ring_courses: continue
            _, lo, hi = self.regions[b]
            path = self.paths[b.k]
            centre = self.unwrap(b.k, b.s, (lo+hi)/2)
            anchor = None   # (far end, side) when the piece is shortened from its boundary end

            def fits(length):
                b.length = length
                if anchor is not None:
                    s = anchor[0]-anchor[1]*length/2
                    b.s = b.s0 = b.st = s % path.length if path.closed else s
                return min(self.boundary_margins(b)) >= 0
            original = b.length
            if fits(original): continue
            if o["allow_custom"]:
                lower, upper = o["min_piece_mm"], original
                if lower <= upper and not fits(lower):
                    # Shortening about the centre leaves a corner past the
                    # boundary (inside face of a tight curve): keep the
                    # piece's inner end and shorten it from the boundary.
                    b.length = original
                    m = self.boundary_margins(b)
                    side = 1 if m[0] < m[1] else -1
                    anchor = (centre+side*original/2, side)
                if lower > upper or not fits(lower):
                    anchor = None
                    b.length = original
                    if self.nudge_inside(b, lo, hi, centre):
                        b.notes.append(f"Boundary fit: moved {b.s0-centre if not path.closed else self.unwrap(b.k, b.s, centre)-centre:+.2f} mm along the course to avoid the opening.")
                        self.boundary_adjustments.append({"course": b.k, "index": b.i, "original_length_mm": original, "length_mm": b.length})
                        continue
                    raise ValueError(f"Course {b.k}: even a {lower:g} mm piece crosses the opening boundary. Adjust the opening or minimum piece length.")
                for _ in range(35):
                    mid = (lower+upper)/2
                    if fits(mid): lower = mid
                    else: upper = mid
                b.length = lower
                self.kinds[b] = "custom"
            elif original >= self.L/2 and fits(self.L/2):
                self.kinds[b] = "half"
            else:
                raise ValueError(f"Course {b.k}: enable custom jamb pieces to fit this curved opening edge.")
            b.notes.append(f"Boundary fit: shortened {original:.3f} to {b.length:.3f} mm to avoid the opening.")
            self.boundary_adjustments.append({"course": b.k, "index": b.i, "original_length_mm": original, "length_mm": b.length})

    def frame(self, b, fitted=False):
        frame = super().frame(b, fitted)
        if self.kinds.get(b) == "lintel":
            frame[0][2] = self.z_base + b.k*self.pitch
        return frame

    def analysis_volume(self, b):
        return 0. if self.kinds[b] == "lintel" else self.W*b.length*self.pitch

    def plate_polys(self, b):
        """Plan of lintel b as convex pieces: a plate W wide that follows the
        course line from one bearing end to the other (curved on a curved
        wall), cut into short straight segments.  The lintel never moves."""
        key = (b.s, b.u, b.length)
        cached = self._plates.get(b)
        if cached and cached[0] == key: return cached[1]
        path = self.paths[b.k]
        _, a, z = self.regions[b]
        n = max(1, int(math.ceil((z-a)/40.)))
        ss = [a+(z-a)*i/n for i in range(n+1)]
        side = []
        for t in ss:
            px, py = path.point(t)
            tx, ty = path.tangent(t, 10.)
            nx, ny = ty, -tx
            side.append(((px+nx*(b.u+self.W/2), py+ny*(b.u+self.W/2)), (px+nx*(b.u-self.W/2), py+ny*(b.u-self.W/2))))
        polys = [[side[i][0], side[i+1][0], side[i+1][1], side[i][1]] for i in range(n)]
        self._plates[b] = (key, polys)
        return polys

    def support_candidates(self, b):
        if b.k == 0: return []
        lintels = [c for c in self.courses[b.k] if self.kinds[c] == "lintel"]
        if self.kinds[b] != "lintel" and lintels:
            # Use the concealed plate when the brick overlaps it. Other head
            # bricks retain their direct jamb contacts; no plate is grounded.
            fp = self.footprint(b)
            if any(overlap(fp, q)[0] > 1e-6 for c in lintels for q in self.plate_polys(c)):
                return lintels + self.courses[b.k-1]
        return [c for c in self.courses[b.k-1] if self.kinds[c] != "lintel"]

    def overhang(self, b, s=None, u=None, sup=None):
        """As Wall.overhang, but a lintel counts by the centre of its contact
        with b, not its own centre: the plate is long and may be curved."""
        sup = self.supports(b, s, u) if sup is None else sup
        tot = sum(a for _c, a, _cen in sup)
        if tot <= 0:
            return None
        refs = [((cen if self.kinds[c] == "lintel" else self.pose(c)[:2]), a) for c, a, cen in sup]
        sx = sum(r[0]*a for r, a in refs)/tot
        sy = sum(r[1]*a for r, a in refs)/tot
        cx, cy, _tx, _ty, xx, xy = self.pose(b, s, u)
        return (cx-sx)*xx+(cy-sy)*xy

    def contact_polygons(self, b, c, s=None, u=None):
        if self.kinds[c] == "lintel":
            fp = self.footprint(b, s, u)
            return [q for seg in self.plate_polys(c) for q in [overlap_poly(fp, seg)] if q]
        if self.kinds[b] == "lintel":
            fc = self.footprint(c)
            return [q for seg in self.plate_polys(b) for q in [overlap_poly(seg, fc)] if q]
        poly = overlap_poly(self.footprint(b, s, u), self.footprint(c))
        if not poly: return []
        plates = [v for v in self.courses[b.k] if self.kinds[v] == "lintel"]
        if not plates:
            return [poly]
        # Subtract the plate from direct masonry contacts. This avoids
        # counting the same bearing area through two parallel paths.
        pieces = [poly]
        for clip in self.plate_polys(plates[0]):
            if poly_signed_area(clip) < 0: clip = clip[::-1]
            pieces = [q for piece in pieces for q in self._outside(piece, clip)]
        return pieces

    @staticmethod
    def _outside(poly, clip):
        """Convex pieces of poly outside the convex polygon clip (ccw)."""
        def halfplane(points, a, z, keep_inside):
            out = []
            def side(p): return (z[0]-a[0])*(p[1]-a[1])-(z[1]-a[1])*(p[0]-a[0])
            if not points: return out
            prev = points[-1]; dp = side(prev)
            for cur in points:
                dc = side(cur)
                pin = dp >= 0 if keep_inside else dp <= 0
                cin = dc >= 0 if keep_inside else dc <= 0
                if pin != cin:
                    t = dp/(dp-dc)
                    out.append((prev[0]+t*(cur[0]-prev[0]), prev[1]+t*(cur[1]-prev[1])))
                if cin: out.append(cur)
                prev, dp = cur, dc
            return out
        pieces, remaining = [], poly
        for a, z in zip(clip, clip[1:]+clip[:1]):
            piece = halfplane(remaining, a, z, False)
            if len(piece) >= 3 and abs(poly_signed_area(piece)) > 1e-6: pieces.append(piece)
            remaining = halfplane(remaining, a, z, True)
            if len(remaining) < 3: break
        return pieces

    def supports(self, b, s=None, u=None):
        if b.k == 0: return []
        out = []
        for c in self.support_candidates(b):
            for poly in self.contact_polygons(b, c, s, u):
                area, centroid = overlap(poly, poly)
                if area > 1e-6: out.append((c, area, centroid))
        return out

    def balance_ends(self, b, s=None, u=None):
        if b.k == 0: return None
        cx, cy, tx, ty, xx, xy = self.pose(b, s, u)
        ts, xs = [], []
        for c in self.support_candidates(b):
            for poly in self.contact_polygons(b, c, s, u):
                for x, y in poly:
                    ts.append((x-cx)*tx+(y-cy)*ty)
                    xs.append((x-cx)*xx+(y-cy)*xy)
        return {"t+": max(ts), "t-": -min(ts), "x+": max(xs), "x-": -min(xs)} if ts else None

    def head_gaps(self, b, s=None, u=None):
        if self.kinds[b] == "lintel": return []
        return [(c, rect_gap(self.footprint(b, s, u), self.footprint(c))) for c in self.courses[b.k] if c is not b and self.kinds[c] != "lintel"]

    def check(self, b, s=None, u=None):
        fails = super().check(b, s, u)
        if self.p["max_move"] > 0 and (abs((b.s if s is None else s)-b.s0) > self.p["max_move"]+1e-6 or abs((b.u if u is None else u)-b.u0) > self.p["max_move"]+1e-6):
            fails.add("movement_limit")
        if self.kinds[b] != "lintel" and min(self.boundary_margins(b, s, u)) < -1e-7: fails.add("opening_boundary")
        if self.kinds[b] == "lintel":
            # Require actual contact on both jambs; do not ground/fix this block.
            # Its own overhang/balance do not apply (ideal member, see constraint_metrics).
            fails -= {"overhang", "balance"}
            left, right, bearing = self.lintel_opening[b]
            mid = (left+right)/2
            contacts = self.supports(b, s, u)
            areas = [sum(area for c, area, _ in contacts if self.unwrap(c.k, c.s, mid) < left),
                     sum(area for c, area, _ in contacts if self.unwrap(c.k, c.s, mid) > right)]
            if min(areas) < self.p["min_contact"]*bearing*self.W:
                fails.add("lintel_bearing")
            else:
                fails.discard("contact")  # bearing regions, not entire beam span
        return fails


def run_opening_check(job, use_cra=True):
    from .cra import run_cra
    from .stages import stage_check
    from .l0qp import l0_repair_qp
    from .l1 import l1_repair
    from .loop import report, _finite, log_fit
    from .fit import FitError, fit_sections
    start = time.time()
    p = resolve_params(job.get("params", {}))
    result = {"units": "mm", "brickL": p["brickL"], "brickW": p["brickW"], "brickH": p["brickH"],
              "mortar_t": p["mortar_t"], "params": p, "bricks": [], "interfaces": [], "frames": [],
              "dropped": [], "stages": None, "use_cra": bool(use_cra), "solver": p["solver"],
              "opening_assumptions": "Opening-aware L0 trust-region QP and L1-guided repair preserve exclusion boundaries and the selected CRA/RBE solver, friction and tensile limits. Region piece counts are retained during repair; automatic dropping/rebonding across openings is disabled. Concealed lintels are hidden, massless ideal rigid supports with explicit jamb contacts, never grounded. Capacity, self-weight, deflection and metal section design are assumed, not checked. Lintels follow the course line (curved on a curved wall); only their bearing on both jambs is checked, not their own overhang or balance. Whole and half bricks at the free wall ends; cut pieces only at the jambs. Construction stages use the configured stage solver; installation within a course is not checked.",
              "log": [], "cra_time": 0., "ok": False, "l0_pass": False, "l1_pass": False, "l1_state": "skipped", "fatal": None}
    try:
        # Same course lines as the plain wall: fit_sections clamps how far each
        # course line may sit sideways from the one below (max_overhang).  On
        # a leaning surface the raw section curves stack bricks whose
        # sideways balance can only be fixed by moving whole columns, which
        # the single-brick L0 repair cannot do.
        sections = [(s["points"], s.get("closed", False)) for s in job["sections"]]
        paths, _counts, _joints, info = fit_sections(sections, p)
        result.update(log_fit(paths, info, p, result["log"]))
        wall = OpeningWall(paths, float(job.get("z_base", 0)), p, job["openings"])
        result["openings"] = wall.openings
        result["boundary_adjustments"] = wall.boundary_adjustments
        cra = {"state": "skipped", "interfaces": []}
        l0_ok = l1_ok = False
        result["equilibrium_method"] = p["solver"] + "_explicit_opening_contacts"
        result["optimization_history"] = []
        for iteration in range(1, p["max_iter"]+1):
            l0_ok, fatal = l0_repair_qp(wall, result["log"])
            cra = {"state": "skipped", "interfaces": []}
            step = {"iteration": iteration, "l0_pass": l0_ok, "l1_state": "skipped", "l1_moves": 0}
            result["optimization_history"].append(step)
            if fatal or not l0_ok:
                result["fatal"] = fatal
                result["log"].append("stop: opening-constrained L0 repair exhausted; L1 requires valid geometry")
                break
            if not use_cra:
                result["log"].append("L0 repair complete; geometry-only mode explicitly skips L1")
                break
            t = time.time()
            cra = run_cra(wall)
            result["cra_time"] += time.time()-t
            step["l1_state"] = cra["state"]
            step["solver_error"] = cra.get("error")
            step["solver_diagnostics"] = cra.get("solver")
            step["failed_interfaces"] = sum(bool(i["fails"]) for i in cra["interfaces"])
            sol = cra.get("solver") or {}
            result["log"].append(f"iteration {iteration}: L0 passed; {p['solver']} {cra['state']} in {time.time()-t:.1f} s, {step['failed_interfaces']} failing interfaces"
                                 + (f"; {sol.get('backend', 'ipopt')} {sol['status']} after {sol['iterations']} iterations" if sol else ""))
            l1_ok = cra["state"] == "solved" and step["failed_interfaces"] == 0
            if l1_ok:
                result["log"].append("L1 passed with explicit concealed-lintel load paths")
                break
            if cra["state"] == "timeout" or iteration == p["max_iter"]:
                result["log"].append("stop: solver timeout or iteration limit; final result remains checked at its reported geometry")
                break
            # Flags from previous trials must not permanently exclude bricks
            # that have since passed L0 from the L1 feedback search.
            for b in wall.bricks():
                if not wall.check(b): b.status = "passed"
            step["l1_moves"] = l1_repair(wall, cra, result["log"])
            if not step["l1_moves"]:
                result["log"].append("stop: L1 found no further permitted moves")
                break
        result["iterations"] = len(result["optimization_history"])
        failures = {b: wall.check(b) for b in wall.bricks()}
        if p["stage_check"] and use_cra and l0_ok and cra["state"] == "solved":
            result["stages"], secs = stage_check(wall, result["log"])
            result["cra_time"] += secs
        bad = {i["upper"] for i in cra["interfaces"] if i["fails"]}
        l1_ok = cra["state"] == "solved" and not bad
        for b in wall.bricks():
            result["bricks"].append({"course": b.k, "index": b.i, "status": "failed" if failures[b] or b in bad else "moved" if wall.deviation(b) > .5 or abs(b.r-b.r0) > math.radians(.5) else "passed",
                "length": b.length, "kind": wall.kinds[b], "hidden": wall.kinds[b] == "lintel", "region": list(wall.regions[b]),
                "frame": wall.frame(b), "fitted_frame": wall.frame(b, fitted=True), "deviation": wall.deviation(b), "rotation": math.degrees(b.r-b.r0),
                "l0_fail": sorted(failures[b]), "notes": b.notes})
        for i in cra["interfaces"]:
            result["interfaces"].append({"upper": [i["upper"].k, i["upper"].i], "lower": [i["lower"].k, i["lower"].i],
                "centroid": [c/MM for c in i["centroid"]], "sigma_t": _finite(i["sigma_t"]) if i["sigma_t"] is not None else None, "P": i["P"],
                "ratio": _finite(i["ratio"]) if i["ratio"] is not None else None, "tensioned": i["tensioned"], "fails": i["fails"]})
        result.update(ok=bool(l0_ok and l1_ok), l0_pass=l0_ok, l1_pass=l1_ok, l1_state=cra["state"],
                      bricks_per_course=wall.counts, head_joints=[wall.head_joint(k) for k in range(len(paths))])
        result["custom_piece_schedule"] = [{"course": b["course"], "index": b["index"], "length_mm": b["length"]} for b in result["bricks"] if b["kind"] == "custom"]
        result["frames"] = [b["frame"] for b in result["bricks"]]
    except (ValueError, RuntimeError, FitError) as exc:
        result["fatal"] = str(exc)
    result["log"].append(result["opening_assumptions"])
    result["time"] = time.time()-start
    result["report"] = report(result)
    return result
