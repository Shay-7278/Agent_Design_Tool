"""Construction-stage check: is the wall stable after each finished course?

L1 (cra.run_cra) solves the finished wall.  A finished wall that passes can
still be unstable while it is built: a brick can be held down by the course
above it, and the mortar has no tensile strength until it sets.  This module
solves the partial wall made of courses 0..K for every K with no tension
(wet mortar) and lists the bricks that need a robot arm to hold them at each
stage.  p["stage_solver"]: "lp" (default) solves a small linear program on
the L0 contact polygons (_LP, about 0.05 s per stage); "rbe" calls compas_cra
(run_cra, a few seconds per stage) and honours p["stage_f_t"].

Per stage K:
* need: the bricks to hold.  With the lp solver and stage_hold = "greedy"
  (default) a minimal set (_LP.greedy_hold), "milp" the fewest
  (_LP.min_hold), "all" the upper brick of every tensioned interface (a set
  that is enough, but often far more than needed: the LP that minimises the
  total tension spreads it over many interfaces).  With rbe: the upper bricks
  of the interfaces that fail (tension over stage_f_t / SF).
* held_ok: the partial wall re-solved with every brick in need fixed (held by
  an arm) passes.  False means holding these bricks is not enough.
* one_arm: the single brick to hold when one is enough (rbe / "all": the first
  single brick, top courses first, at most stage_max_tries tried).

A brick is held from the stage where it first needs support until the first
later stage that passes without it (usually after the course above is laid).
Stages are whole courses: the states while a course is being laid, brick by
brick, are not checked.

The LP has no friction: horizontal contacts carry only vertical forces.  RBE
with friction (compas_cra) can balance a leaning stack with friction couples
(opposite friction on a brick's top and bottom faces) that a block tipping
about an edge cannot mobilise; on leaning walls it then finds no tension where
the LP (and RBE with mu = 0) needs it.  The LP is the conservative check.

To build without holds, the course lines themselves are laid out so the lean
cannot add up in one direction (p["stage_fit"], fit.clamp_paths).
"""

from __future__ import division

import time

from .cra import run_cra
from .params import G, MM, TENSION_TOL


def _key(b):
    return [b.k, b.i]


def _ok(res):
    return res["state"] == "solved" and not res["need"]


class _LP(object):
    """No-tension equilibrium as a linear program (stage_solver = "lp").

    The bricks only turn in plan, so every contact is horizontal and the only
    load is gravity: no horizontal force is needed anywhere, and rigid-block
    equilibrium reduces to vertical forces at the corners of each contact
    polygon (the same polygons L0 uses).  Per free brick: sum of vertical
    forces = weight, and their moments about the brick centre = 0 (3 rows).
    Each corner force is fp - fn with fp, fn >= 0; the LP minimises the total
    tension sum(fn).  Zero tension = stable as a dry stack (what RBE checks,
    friction never matters here); interfaces with fn > 0 need tension, and
    their upper bricks need holding.  Only f_t = 0 is checked (any tension
    fails).
    """

    def __init__(self, wall, bricks=None):
        """bricks: the bricks to set up (default all; a partial wall is enough
        when only its stages are solved)."""
        from .geom2d import overlap_poly
        p = wall.p
        self.wall = wall
        self.weight = {}
        self.centre = {}
        self.itfs = []          # (upper, lower, [(x, y)] in m)
        for b in (wall.bricks() if bricks is None else bricks):
            vol = (wall.analysis_volume(b) if hasattr(wall, "analysis_volume") else wall.W*b.length*(wall.H+p["mortar_t"])) * MM**3
            self.weight[b] = p["density"] * vol * G
            self.centre[b] = tuple(c * MM for c in wall.pose(b)[:2])
            if b.k == 0:
                continue
            fp = wall.footprint(b)
            for c in dict.fromkeys(c for c, _a, _cen in wall.supports(b)):
                polys = wall.contact_polygons(b, c) if hasattr(wall, "contact_polygons") else [overlap_poly(fp, wall.footprint(c))]
                for poly in polys:
                    if poly:
                        self.itfs.append((b, c, [(x * MM, y * MM) for x, y in poly]))

    def _system(self, nodes, held=()):
        """Equilibrium rows of the free bricks of `nodes` (course 0 and `held`
        are supports): A f = rhs with one column per contact corner force f
        (compression +).  Returns (A csr, rhs, free bricks, row index per free
        brick, interfaces [(up, lo, poly)], owner = interface index per column)."""
        import numpy as np
        from scipy.sparse import coo_matrix

        nodes = set(nodes)
        held = set(held)
        free = sorted((b for b in nodes if b.k > 0 and b not in held), key=_key)
        row = dict((b, 3 * n) for n, b in enumerate(free))
        itfs = [t for t in self.itfs if t[0] in nodes and t[1] in nodes]
        ri, ci, vals = [], [], []
        owner = []
        for n, (up, lo, poly) in enumerate(itfs):
            for x, y in poly:
                col = len(owner)
                # corner force f (compression +) pushes up on `up`, down on `lo`
                for b, sgn in ((up, 1.0), (lo, -1.0)):
                    if b in row:
                        cx, cy = self.centre[b]
                        r = row[b]
                        for dr, v in ((0, sgn), (1, sgn * (x - cx)), (2, sgn * (y - cy))):
                            ri.append(r + dr)
                            ci.append(col)
                            vals.append(v)
                owner.append(n)
        A = coo_matrix((vals, (ri, ci)), shape=(3 * len(free), len(owner))).tocsr()
        rhs = np.zeros(3 * len(free))
        for b, r in row.items():
            rhs[r] = self.weight[b]
        return A, rhs, free, row, itfs, owner

    def solve(self, nodes, held=()):
        """{"state": "solved" | "failed", "need": [upper bricks of tensioned
        interfaces], "interfaces": [...], "tension": total [N]}.

        Minimises the total tension; "need" lists the upper brick of every
        interface left with tension.  That is a set of bricks whose holding is
        enough, not the fewest: see min_hold."""
        import numpy as np
        from scipy.optimize import linprog
        from scipy.sparse import hstack

        A, rhs, free, _row, itfs, owner = self._system(nodes, held)
        if not free:
            return {"state": "solved", "need": [], "interfaces": [], "tension": 0.0}
        # f = fp - fn, fp, fn >= 0; minimise sum(fn)
        nc = A.shape[1]
        res = linprog(np.concatenate([np.zeros(nc), np.ones(nc)]), A_eq=hstack([A, -A]).tocsr(),
                      b_eq=rhs, bounds=(0, None), method="highs")
        if res.status != 0:
            return {"state": "failed", "need": [], "interfaces": [], "error": res.message}
        fp, fn = res.x[:nc], res.x[nc:]
        bad = set(owner[j] for j in range(nc) if fn[j] > TENSION_TOL)
        cols = [[] for _ in itfs]
        for j, n in enumerate(owner):
            cols[n].append(j)
        interfaces = []
        for n, (up, lo, poly) in enumerate(itfs):
            f = [fp[j] - fn[j] for j in cols[n]]
            P = float(sum(f))
            cx = sum(q[0] for q in poly) / len(poly)
            cy = sum(q[1] for q in poly) / len(poly)
            z = self.wall.frame(up)[0][2] * MM
            # centre of pressure of the corner forces (None when not in compression)
            cop = ([sum(fi * q[0] for fi, q in zip(f, poly)) / P,
                    sum(fi * q[1] for fi, q in zip(f, poly)) / P, z] if P > TENSION_TOL else None)
            interfaces.append({"upper": up, "lower": lo, "centroid": [cx, cy, z], "cop": cop,
                               "P": P, "T": float(sum(fn[j] for j in cols[n])),
                               "sigma_t": None, "ratio": None,
                               "tensioned": n in bad, "fails": n in bad})
        return {"state": "solved", "tension": float(fn.sum()), "interfaces": interfaces,
                "need": sorted(set(itfs[n][0] for n in bad), key=lambda b: (-b.k, b.i))}

    def greedy_hold(self, nodes, start=(), tries=12):
        """A small set of bricks to hold so that `nodes` stands with no
        tension: start from `start` (the bricks held at the stage before, so
        an arm keeps its brick), add the candidate whose holding leaves the
        least total tension (candidates: both bricks of the most tensioned
        interfaces, at most `tries` per step) until none is left, then drop
        every held brick that turns out not to be needed (oldest first).
        Minimal (no brick can be released), not always the fewest.

        Returns {"state": "solved" | "failed", "hold": [bricks], "optimal": False}."""
        nodes = list(nodes)
        inside = set(nodes)
        held = [b for b in start if b in inside and b.k > 0]
        res = self.solve(nodes, held)
        while res["state"] == "solved" and res["need"]:
            cand = []
            for r in sorted(res["interfaces"], key=lambda r: -r["T"]):
                if not r["tensioned"]:
                    break
                for b in (r["upper"], r["lower"]):
                    if b.k > 0 and b not in held and b not in cand:
                        cand.append(b)
                if len(cand) >= tries:
                    break
            best = None
            for b in cand[:tries]:
                rb = self.solve(nodes, held + [b])
                if rb["state"] == "solved" and (best is None or rb["tension"] < best[1]["tension"]):
                    best = (b, rb)
            if best is None:
                return {"state": "failed", "hold": held, "optimal": False}
            held.append(best[0])
            res = best[1]
        if res["state"] != "solved":
            return {"state": "failed", "hold": held, "optimal": False}
        for b in list(held):
            rest = [c for c in held if c is not b]
            if _ok(self.solve(nodes, rest)):
                held = rest
        return {"state": "solved", "optimal": False,
                "hold": sorted(held, key=lambda b: (-b.k, b.i))}

    def min_hold(self, nodes, held=(), time_limit=30.0):
        """Fewest bricks to hold (fixed, like course 0) so that the partial wall
        `nodes` stands with no tension anywhere: a MILP with a binary z_b per
        free brick; a held brick gets a support wrench (vertical force and two
        moments) bounded by M * z_b.  Ties go to the bricks in the top courses
        (the ones just laid, still in reach of the arm).

        Returns {"state": "solved" | "failed", "hold": [bricks], "optimal": bool}."""
        import numpy as np
        from scipy.optimize import Bounds, LinearConstraint, milp
        from scipy.sparse import coo_matrix, hstack

        A, rhs, free, row, _itfs, _owner = self._system(nodes, held)
        if not free:
            return {"state": "solved", "hold": [], "optimal": True}
        nc, nb = A.shape[1], len(free)
        wtot = sum(self.weight[b] for b in free)
        xs = [self.centre[b][0] for b in free]
        ys = [self.centre[b][1] for b in free]
        lever = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
        # wrench columns: Fz, Mx-row, My-row per brick (3 * nb), then z (nb)
        S = coo_matrix((np.ones(3 * nb), (np.arange(3 * nb), np.arange(3 * nb))),
                       shape=(3 * nb, 3 * nb))
        Z = coo_matrix((3 * nb, nb))
        eq = hstack([A, S, Z]).tocsr()
        # |w_i| <= M_i z_b  ->  w_i - M_i z_b <= 0 and -w_i - M_i z_b <= 0
        big = np.array([wtot, wtot * lever, wtot * lever] * nb)
        zi = np.repeat(np.arange(nb), 3)
        r = np.arange(3 * nb)
        W = coo_matrix((np.ones(3 * nb), (r, r)), shape=(3 * nb, 3 * nb))
        Mz = coo_matrix((-big, (r, zi)), shape=(3 * nb, nb))
        up_ = hstack([coo_matrix((3 * nb, nc)), W, Mz])
        lo_ = hstack([coo_matrix((3 * nb, nc)), -W, Mz])
        cons = [LinearConstraint(eq, rhs, rhs),
                LinearConstraint(up_.tocsr(), -np.inf, 0.0),
                LinearConstraint(lo_.tocsr(), -np.inf, 0.0)]
        top = max(b.k for b in free)
        cost = np.concatenate([np.zeros(nc + 3 * nb),
                               [1.0 + 1e-3 * (top - b.k) / max(top, 1) for b in free]])
        integrality = np.concatenate([np.zeros(nc + 3 * nb), np.ones(nb)])
        lb = np.concatenate([np.zeros(nc), -np.inf * np.ones(3 * nb), np.zeros(nb)])
        ub = np.concatenate([np.inf * np.ones(nc + 3 * nb), np.ones(nb)])
        res = milp(cost, constraints=cons, integrality=integrality, bounds=Bounds(lb, ub),
                   options={"time_limit": time_limit, "disp": False})
        if res.x is None:
            return {"state": "failed", "hold": [], "optimal": False, "error": res.message}
        z = res.x[nc + 3 * nb:]
        hold = sorted((b for n, b in enumerate(free) if z[n] > 0.5), key=lambda b: (-b.k, b.i))
        return {"state": "solved", "hold": hold, "optimal": res.status == 0}


class _RBE(object):
    """The same question asked of compas_cra (stage_solver = "rbe" / "cra")."""

    def __init__(self, wall):
        self.wall = wall
        self.allow = wall.p["stage_f_t"] / wall.p["SF"]

    def solve(self, nodes, held=()):
        res = run_cra(self.wall, nodes=nodes, held=held, allow=self.allow)
        out = {"state": res["state"], "need": [], "error": res.get("error")}
        if res["state"] == "solved":
            out["need"] = sorted(set(r["upper"] for r in res["interfaces"] if r["fails"]),
                                 key=lambda b: (-b.k, b.i))
        elif res["state"] == "geometry":
            out["need"] = sorted(res.get("floating", []), key=lambda b: (-b.k, b.i))
        return out


def stage_check(wall, log):
    """Solve courses 0..K for K = 1..top.  Returns (summary dict, solve time [s])."""
    p = wall.p
    use_lp = p["stage_solver"] == "lp"
    solver = _LP(wall) if use_lp else _RBE(wall)
    bricks = list(wall.bricks())
    top = max(b.k for b in bricks) if bricks else 0
    stages = []
    t_cra = 0.0
    held_since = {}    # brick -> first stage it needs holding
    spans = []         # [brick, from stage, to stage (last stage held) or None]
    prev_hold = []     # bricks held at the stage before (greedy_hold starts there)
    for K in range(1, top + 1):
        nodes = [b for b in bricks if b.k <= K]
        t0 = time.time()
        res = solver.solve(nodes)
        st = {"course": K, "state": res["state"], "need": [], "held_ok": None, "one_arm": None,
              "arms": 0}
        need = res["need"]
        if need and use_lp and p["stage_hold"] != "all":
            # a small set of bricks to hold, not every tensioned interface
            mh = (solver.min_hold(nodes, time_limit=p["stage_milp_time"])
                  if p["stage_hold"] == "milp" else solver.greedy_hold(nodes, start=prev_hold))
            if mh["state"] == "solved" and mh["hold"]:
                st["upper_bound"] = len(need)
                need = mh["hold"]
                st["optimal"] = mh["optimal"]
            st["held_ok"] = _ok(solver.solve(nodes, held=need))
            st["one_arm"] = _key(need[0]) if len(need) == 1 and st["held_ok"] else None
            st["arms"] = len(need)
        elif need:
            st["held_ok"] = _ok(solver.solve(nodes, held=need))
            if len(need) == 1:
                st["one_arm"] = _key(need[0]) if st["held_ok"] else None
            else:
                for b in need[:max(0, p["stage_max_tries"])]:
                    if _ok(solver.solve(nodes, held=[b])):
                        st["one_arm"] = _key(b)
                        break
            st["arms"] = 1 if st["one_arm"] else len(need)
        prev_hold = list(need)
        st["need"] = [_key(b) for b in need]
        st["time"] = time.time() - t0
        t_cra += st["time"]
        stages.append(st)

        # hold spans: a brick stays held until a stage no longer needs it
        now = set(need)
        for b in list(held_since):
            if b not in now:
                spans.append([b, held_since.pop(b), K - 1])
        for b in need:
            held_since.setdefault(b, K)

        if res["state"] in ("failed", "timeout"):
            log.append("stage {}: {} solve {} ({}); bricks to hold unknown".format(
                K, p["stage_solver"], res["state"], res.get("error") or "cra_timeout"))
    for b, k0 in held_since.items():
        spans.append([b, k0, None])      # still needed when the wall is finished

    unknown = [s["course"] for s in stages if s["state"] in ("failed", "timeout")]
    needy = [s for s in stages if s["need"]]
    multi = [s for s in needy if not s["one_arm"]]
    log.append("construction stages ({}, courses 0..K, f_t = {:.0f} kPa; bricks as course/index): "
               "{} stage(s), {} need "
               "holding, {} need more than one held brick, {:.2f} s{}".format(
                   p["stage_solver"], 0.0 if use_lp else p["stage_f_t"] / 1e3, len(stages),
                   len(needy), len(multi), t_cra,
                   "; solve did not finish at stage(s) " + " ".join(str(k) for k in unknown)
                   if unknown else ""))
    for s in needy:
        log.append("  stage {}: hold {} brick(s) {}{}; {}".format(
            s["course"], len(s["need"]), " ".join("{}/{}".format(k, i) for k, i in s["need"]),
            " ({}; {} interface(s) tensioned)".format(
                "fewest" if s.get("optimal") else "minimal", s["upper_bound"])
            if "upper_bound" in s else "",
            "one arm: hold {}/{}".format(*s["one_arm"]) if s["one_arm"] else
            ("holding all of them is stable" if s["held_ok"] else
             "NOT stable even with all of them held")))
    spans.sort(key=lambda t: (t[1], t[0].k, t[0].i))
    for b, k0, k1 in spans:
        log.append("  brick {}/{}: hold from stage {} {}".format(
            b.k, b.i, k0, "until the wall is finished (unstable as built)" if k1 is None else
            "through stage {} (released once course {} is laid)".format(k1, k1 + 1)))
    summary = {
        "f_t": p["stage_f_t"],
        "stages": stages,
        "holds": [{"brick": _key(b), "from": k0, "to": k1} for b, k0, k1 in spans],
        "max_arms": max([s["arms"] for s in stages] or [0]),
        "unknown": unknown,
    }
    return summary, t_cra

