"""Diagnostic: compare the construction-stage LP (stages._LP) with RBE (run_cra)
on the same partial walls.  Not part of the check.

    uv run physics_check/diag_stage.py job.json [K ...]

Runs the normal loop on job.json (stage check replaced by a hook that keeps the
wall), then for each K (default: the top course) solves courses 0..K with both
solvers at f_t = 0 and prints how much tension each finds and where.
"""

from __future__ import print_function

import json
import sys

import numpy as np
import scipy.optimize

import pc.loop as loop
from pc.cra import run_cra
from pc.params import TENSION_TOL
from pc.stages import _LP

captured = {}


def _hook(wall, log):
    captured["wall"] = wall
    return None, 0.0


def lp_detail(lp, nodes):
    """Solve like _LP.solve and return per-interface tension sums [N]."""
    box = {}
    orig = scipy.optimize.linprog

    def spy(*a, **k):
        box["res"] = orig(*a, **k)
        return box["res"]

    scipy.optimize.linprog = spy
    try:
        out = lp.solve(nodes)
    finally:
        scipy.optimize.linprog = orig
    nodes = set(nodes)
    itfs = [t for t in lp.itfs if t[0] in nodes and t[1] in nodes]
    fn = box["res"].x[1::2]
    per, j = [], 0
    for up, lo, poly in itfs:
        per.append((up, lo, float(fn[j:j + len(poly)].sum())))
        j += len(poly)
    return out, per, float(box["res"].fun)


def main(argv):
    job = json.load(open(argv[0]))
    loop.stage_check = _hook
    res = loop.run_check(job)
    print("loop: L0 {} L1 {} ({})".format(res["l0_pass"], res["l1_pass"], res["l1_state"]))
    wall = captured.get("wall")
    if wall is None:
        print("stage hook not reached (L1 did not solve)")
        return 1
    bricks = list(wall.bricks())
    top = max(b.k for b in bricks)
    flags = [a for a in argv[1:] if a.startswith("--")]
    ks = [int(a) for a in argv[1:] if not a.startswith("--")] or [top]
    lp = _LP(wall)
    wmax = max(lp.weight.values())
    print("brick weight max {:.2f} N; LP tol {:.2e} N; RBE TENSION_TOL {:.0e} N".format(
        wmax, 1e-6 * wmax, TENSION_TOL))
    for K in ks:
        nodes = [b for b in bricks if b.k <= K]
        out, per, total = lp_detail(lp, nodes)
        t = np.array([v for _u, _l, v in per])
        print("\n== stage {} ({} bricks, {} LP interfaces) ==".format(K, len(nodes), len(per)))
        print("LP: min total tension {:.4f} N, need {} brick(s)".format(total, len(out["need"])))
        for thr in (1e-5, 1e-3, 1e-2, 1e-1, 1.0):
            print("  interfaces with tension > {:g} N: {}".format(thr, int((t > thr).sum())))
        for up, lo, v in sorted(per, key=lambda r: -r[2])[:8]:
            if v > 0:
                print("  {}/{} on {}/{}: {:.4f} N".format(up.k, up.i, lo.k, lo.i, v))
        variants = [("RBE", {})]
        if "--mu0" in flags:
            variants.append(("RBE mu=0", {"mu": 0.0}))
        if "--penalty" in flags:
            variants.append(("CRA penalty", {"solver": "cra_penalty"}))
        for label, over in variants:
            saved = dict((k, wall.p[k]) for k in over)
            wall.p.update(over)
            try:
                r = run_cra(wall, nodes=nodes, allow=0.0)
            finally:
                wall.p.update(saved)
            if r["state"] != "solved":
                print("{}: {} ({})".format(label, r["state"], r.get("error")))
                continue
            ten = [x for x in r["interfaces"] if x["tensioned"]]
            print("{} (f_t = 0): {} interfaces, {} tensioned (> {:g} N per corner)".format(
                label, len(r["interfaces"]), len(ten), TENSION_TOL))
            for x in ten[:5]:
                print("  {}/{} on {}/{}: sigma_t {}".format(
                    x["upper"].k, x["upper"].i, x["lower"].k, x["lower"].i,
                    "{:.0f} Pa".format(x["sigma_t"]) if x["sigma_t"] is not None else "-"))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
