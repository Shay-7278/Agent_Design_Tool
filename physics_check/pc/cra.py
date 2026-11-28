"""Steps 5-6: compas_cra penalty solve and the per-interface tensile stress.

compas / compas_cra are imported inside ``_solve`` only, so
``polygon_section`` and ``interface_stress`` run without them.
"""

from __future__ import division

from .params import EPS, G, MM, TENSION_TOL


def polygon_section(pts2):
    """Area, centroid and central second moments (Ixx, Iyy, Ixy) of a polygon."""
    a = cx = cy = ixx = iyy = ixy = 0.0
    n = len(pts2)
    for i in range(n):
        x1, y1 = pts2[i]
        x2, y2 = pts2[(i + 1) % n]
        c = x1 * y2 - x2 * y1
        a += c
        cx += (x1 + x2) * c
        cy += (y1 + y2) * c
        ixx += (y1 * y1 + y1 * y2 + y2 * y2) * c     # integral y^2
        iyy += (x1 * x1 + x1 * x2 + x2 * x2) * c     # integral x^2
        ixy += (x1 * y2 + 2 * x1 * y1 + 2 * x2 * y2 + x2 * y1) * c
    a *= 0.5
    if abs(a) < EPS:
        return 0.0, (0.0, 0.0), 0.0, 0.0, 0.0
    cx /= 6.0 * a
    cy /= 6.0 * a
    ixx, iyy, ixy = ixx / 12.0, iyy / 12.0, ixy / 24.0
    if a < 0:
        a, ixx, iyy, ixy = -a, -ixx, -iyy, -ixy
    return a, (cx, cy), ixx - a * cy * cy, iyy - a * cx * cx, ixy - a * cx * cy


def interface_stress(points, origin, xaxis, yaxis, forces):
    """Net tensile stress from the CRA corner forces of one interface.

    Fits the linear stress distribution sigma = P/A + bending that reproduces
    the corner resultant P and its moments about the polygon centroid, and
    returns the largest tension at a polygon vertex: M/Z - P/A, using the
    contact polygon's own A and Z (biaxial form).  Inputs in m and the compas
    kg-force units; outputs in Pa / N / m.

    Returns dict(sigma_t, P, centroid (world), cop (world) or None, tensioned).
    """
    loc = []
    for q in points:
        d = [q[0] - origin[0], q[1] - origin[1], q[2] - origin[2]]
        loc.append((sum(d[i] * xaxis[i] for i in range(3)), sum(d[i] * yaxis[i] for i in range(3))))
    A, (cr, cs), Ixx, Iyy, Ixy = polygon_section(loc)
    Nf = [(f["c_np"] - f["c_nn"]) * G for f in forces]   # compression +
    tensioned = any(f["c_nn"] * G > TENSION_TOL for f in forces)
    P = sum(Nf)
    Mr = sum(n * (r - cr) for n, (r, _s) in zip(Nf, loc))   # first moment along x
    Ms = sum(n * (s - cs) for n, (_r, s) in zip(Nf, loc))   # first moment along y
    # sigma(x, y) = P/A + bx*x + by*y  with  [Iyy Ixy; Ixy Ixx] [bx; by] = [Mr; Ms]
    det = Iyy * Ixx - Ixy * Ixy
    if A <= 0 or abs(det) < 1e-30:
        sigma_t = float("inf") if tensioned else 0.0
    else:
        bx = (Mr * Ixx - Ms * Ixy) / det
        by = (Ms * Iyy - Mr * Ixy) / det
        sigma_t = max(-(P / A + bx * (r - cr) + by * (s - cs)) for r, s in loc)

    def world(r, s):
        return [origin[i] + r * xaxis[i] + s * yaxis[i] for i in range(3)]

    cop = world(cr + Mr / P, cs + Ms / P) if P > EPS else None
    return {"sigma_t": sigma_t, "P": P, "A": A, "centroid": world(cr, cs), "cop": cop,
            "tensioned": tensioned}


# IPOPT options added to compas_cra's penalty options (tol 1e-8 is kept).  On
# brick walls IPOPT reaches the solution in a few dozen iterations - force
# balance at ~1e-8, objective constant to 8 digits - and then never meets
# tol: the dual infeasibility hovers around 1e-4 and spikes to ~1e3 every
# few iterations, which also resets IPOPT's default 15-iteration acceptable
# count, so the solve runs until cra_timeout.  These options stop it as
# "acceptable" after 3 iterations in a row with the scaled overall error
# below 1e-3, the force balance within acceptable_constr_viol_tol (1e-5 in
# compas_cra) and the objective changing by less than 1e-8 (relative).
# compas_cra's own tolerances (tol, mu strategy) are left unchanged: its
# notes say they select the force distribution on indeterminate contacts.
#
# mumps_scaling 8 (MUMPS iterative row/column scaling instead of the default
# automatic choice): almost all of the solve time is MUMPS factorization, and
# the default scaling delays tens of thousands of pivots.  On a 170-brick
# wall it cut the solve by ~15-25% with identical forces (4e-14 N).  MUMPS
# in compas_cra is built without OpenMP, and OpenBLAS threads had no effect.
EARLY_STOP = {
    "acceptable_tol": 1e-3,
    "acceptable_iter": 3,
    "acceptable_obj_change_tol": 1e-8,
    "mumps_scaling": 8,
}


IPOPT_INF = 1e19    # compas_cra's (IPOPT's) "no bound"


class _QPResult(object):
    """The parts of compas_cra's NLPResult that _solve uses."""

    def __init__(self, x, status, message, iterations, success):
        self.x, self.status, self.status_message = x, status, message
        self.iterations, self.success, self.backend = iterations, success, "clarabel"


def _solve_qp_clarabel(problem):
    """Solve compas_cra's RBE problem (an NLPProblem that is a convex QP:
    constant Hessian, linear constraints) with Clarabel, a convex
    interior-point solver.

    IPOPT solves the same QP as a general nonlinear program.  When a wall
    needs tension, the 1e6 weight on the tension variables against 1 on
    compression and friction badly scales the problem for it: hundreds to
    thousands of iterations (or Maximum_Iterations_Exceeded) where a wall
    without tension takes ~20.  Clarabel reaches the same optimum in ~30-40
    iterations either way (e.g. 0.4 s on a 277-brick wall that timed IPOPT
    out at 300 s).

    The QP is read off the problem's own callbacks, so it is exactly the
    problem IPOPT would get.  Returns (_QPResult or None, note): None when
    Clarabel is not installed or gives no verified solution (the caller then
    uses IPOPT); note says why.
    """
    try:
        import clarabel
    except ImportError:
        return None, "clarabel not installed"
    import numpy as np
    import scipy.sparse as sp

    n, m = problem.n, problem.m
    zero = np.zeros(n)
    # objective 1/2 x'Hx + q'x: Hessian of a quadratic (lower triangle, sums
    # duplicates), q = gradient at 0
    hv = problem.hessian(zero, 1.0, np.zeros(m))
    H = sp.coo_matrix((hv, (problem.hess_rows, problem.hess_cols)), shape=(n, n)).tocsr()
    H = H + sp.triu(H.T, k=1)                  # lower triangle -> upper for Clarabel
    P = sp.triu(H).tocsc()
    q = np.asarray(problem.gradient(zero), dtype=float)
    # constraints g(x) = Jx + g0
    J = sp.coo_matrix((problem.jacobian(zero), (problem.jac_rows, problem.jac_cols)),
                      shape=(m, n)).tocsr()
    g0 = np.asarray(problem.constraints(zero), dtype=float)
    gl, gu = problem.g_l - g0, problem.g_u - g0

    def bounded(v):
        # compas_cra writes "no bound" as +-1e19 (IPOPT's convention,
        # nlp_upper/lower_bound_inf), not inf: kept as rows, such bounds
        # would swamp the problem's scaling
        return np.abs(v) < IPOPT_INF

    eq = np.flatnonzero(problem.g_l == problem.g_u)
    up = np.flatnonzero((problem.g_l != problem.g_u) & bounded(problem.g_u))
    lo = np.flatnonzero((problem.g_l != problem.g_u) & bounded(problem.g_l))
    I = sp.identity(n, format="csr")
    xl, xu = np.flatnonzero(bounded(problem.x_l)), np.flatnonzero(bounded(problem.x_u))
    # Clarabel: Ax + s = b, s in cones (zero cone = equalities, then s >= 0)
    A = sp.vstack([J[eq], J[up], -J[lo], -I[xl], I[xu]]).tocsc()
    b = np.concatenate([gu[eq], gu[up], -gl[lo], -problem.x_l[xl], problem.x_u[xu]])
    cones = [clarabel.ZeroConeT(len(eq)), clarabel.NonnegativeConeT(A.shape[0] - len(eq))]
    settings = clarabel.DefaultSettings()
    settings.verbose = False
    sol = clarabel.DefaultSolver(P, q, A, b, cones, settings).solve()
    status = str(sol.status)
    if not status.endswith("Solved"):           # Solved or AlmostSolved
        return None, "clarabel {} after {} iterations".format(status, sol.iterations)
    x = np.array(sol.x)
    # accept only a solution that satisfies the problem's own constraints,
    # to IPOPT's default constr_viol_tol (1e-4) relative to the loads
    # (Clarabel reports AlmostSolved when it stops a little short of its own,
    # tighter, tolerances)
    g = problem.constraints(x)
    scale = max(1.0, float(np.abs(problem.g_u[eq]).max()) if len(eq) else 1.0)
    excess = np.concatenate([np.abs(g[eq] - problem.g_u[eq]), g[up] - problem.g_u[up],
                             problem.g_l[lo] - g[lo], problem.x_l[xl] - x[xl],
                             x[xu] - problem.x_u[xu], [0.0]])
    if excess.max() > 1e-4 * scale:
        return None, "clarabel {}: constraint violation {:.2e} (loads {:.2e})".format(
            status, excess.max(), scale)
    return _QPResult(x, status, "clarabel " + status, sol.iterations, True), None


def _solve(frames, dims, supports, p, contacts=None, massless=()):
    """Build the compas_cra assembly and run the penalty solve.

    Plain data in and out (lists, dicts), so it can run in a child process.
    frames: [[origin, xaxis, yaxis]] per node, in m; dims: [(W, L, H)] per
    node, in m (L differs for half bricks).
    Returns dict(state = 'solved' | 'geometry' | 'failed', n_interfaces,
    floating [node], edges [(u, v, [interface dict])], error, solver =
    {status, message, iterations} of the IPOPT run).
    """
    import contextlib
    import io

    from compas.geometry import Box
    from compas.geometry import Frame
    from compas_assembly.datastructures import Block
    from compas_cra.algorithms import assembly_interfaces_numpy
    from compas_cra.datastructures import CRA_Assembly
    from compas_cra.equilibrium import cra_native
    from compas_cra.equilibrium import cra_penalty_problem
    from compas_cra.equilibrium import rbe_problem
    from compas_cra.nlp import solve_nlp

    assembly = CRA_Assembly()
    class IdealSupport(Block):
        def volume(self):
            return 0.0
    for node, ((o, x, y), (W, L, H)) in enumerate(zip(frames, dims)):
        block_type = IdealSupport if node in massless else Block
        assembly.add_block(block_type.from_shape(Box(W, L, H, frame=Frame(o, x, y))), node=node)
    assembly.set_boundary_conditions(supports)
    if contacts is None:
        assembly_interfaces_numpy(assembly, nmax=p["nmax"], tmax=p["tmax"], amin=p["amin"])
    else:
        # Explicit bearing polygons permit an ideal, zero-thickness lintel
        # without overlapping solid blocks or fixing the masonry above it.
        from compas.geometry import Polygon
        for lower, upper, points in contacts:
            poly = Polygon(points)
            if poly.area >= p["amin"]:
                assembly.add_to_interfaces(lower, upper, poly.area, points,
                    Frame(points[0], [1, 0, 0], [0, 1, 0]))

    graph = assembly.graph
    n_itf = graph.number_of_edges()
    # isolated / floating blocks: free blocks not connected to a support
    seen = set(supports)
    stack = list(supports)
    while stack:
        n = stack.pop()
        for m in graph.neighbors(n):
            if m not in seen:
                seen.add(m)
                stack.append(m)
    floating = [n for n in range(len(frames)) if n not in seen]
    if floating:
        return {"state": "geometry", "floating": floating, "n_interfaces": n_itf}

    # cra_penalty: same problem and IPOPT options as compas_cra's
    # cra_penalty_solve, plus EARLY_STOP (see there).  rbe: same problem and
    # options (IPOPT defaults) as compas_cra's rbe_solve - a convex QP over
    # the contact forces only, no block displacements, so much faster, but it
    # can accept force distributions the blocks cannot kinematically produce.
    # Both give the forces in the same layout (shift 4: c_np, c_nn, c_u, c_v).
    # Uses compas_cra internals (_CRA_PENALTY_OPTIONS, _result_to_assembly;
    # compas_cra 0.8.0).
    if p.get("solver") == "rbe":
        build, opts = rbe_problem, None
    else:
        build, opts = cra_penalty_problem, dict(cra_native._CRA_PENALTY_OPTIONS)
        opts.update(EARLY_STOP)
    with contextlib.redirect_stdout(io.StringIO()):   # compas_cra prints per block
        problem, layout = build(assembly, mu=p["mu"], density=p["density"])
        if massless and p.get("solver") != "rbe":
            # CRA's standard contact closure eps must not be counted twice
            # through an ideal zero-thickness support. Its top contact has
            # zero closure; its jamb contacts keep the ordinary mortar eps.
            # Otherwise direct jamb->brick and jamb->plate->brick paths
            # impose contradictory displacements in the penalty problem.
            import numpy as np
            vertices, offset = [], 0
            for lower, upper in graph.edges():
                for interface in graph.edge_attribute((lower, upper), "interfaces"):
                    count = len(interface.points)
                    if lower in massless:
                        vertices.extend(range(offset, offset+count))
                    offset += count
            vertices = np.asarray(vertices, dtype=int)
            ct = len(problem.g_l)-6*layout["nv"]
            old_constraints, old_jacobian = problem.constraints, problem.jacobian
            selected = np.isin(problem.jac_rows-ct, vertices) & (problem.jac_cols == 4*(problem.jac_rows-ct))
            def constraints(x):
                values = old_constraints(x)
                values[ct+vertices] -= 1e-4*x[4*vertices]
                return values
            def jacobian(x):
                values = old_jacobian(x)
                values[selected] -= 1e-4
                return values
            problem.constraints, problem.jacobian = constraints, jacobian
        result, fallback = None, None
        if p.get("solver") == "rbe" and p.get("rbe_backend", "clarabel") == "clarabel":
            result, fallback = _solve_qp_clarabel(problem)
        if result is None:
            result = solve_nlp(problem, backend="native", options=opts)
    solver = {"status": result.status, "message": result.status_message,
              "iterations": result.iterations, "backend": getattr(result, "backend", "ipopt")}
    if fallback:
        solver["fallback"] = fallback
    if not result.success:
        return {"state": "failed", "n_interfaces": n_itf, "solver": solver,
                "error": "solve failed: {} ({})".format(result.status, result.status_message)}
    cra_native._result_to_assembly(result.x, layout, assembly, shift=4)

    edges = []
    for u, v in graph.edges():
        itfs = []
        for itf in graph.edge_attribute((u, v), "interfaces"):
            if not itf.forces:
                continue
            fr = itf.frame
            itfs.append({"points": [list(q) for q in itf.points], "origin": list(fr.point),
                         "xaxis": list(fr.xaxis), "yaxis": list(fr.yaxis),
                         "forces": [dict(f) for f in itf.forces]})
        edges.append((u, v, itfs))
    return {"state": "solved", "n_interfaces": n_itf, "edges": edges, "solver": solver}


def _solve_child(conn, args):
    """Child-process entry: run _solve and send the result back."""
    try:
        conn.send(("ok", _solve(*args)))
    except Exception as err:  # noqa: BLE001 - report anything to the parent
        conn.send(("error", "{}: {}".format(type(err).__name__, err)))
    finally:
        conn.close()


def _solve_with_timeout(args, timeout):
    """Run _solve in a spawned child process; kill it after timeout seconds.

    Returns the _solve dict, or dict(state='timeout') if the limit is hit.
    A thread or signal cannot stop the solver (it runs in compiled code, and
    Windows has no SIGALRM), so the solve runs in its own process.
    """
    import multiprocessing as mp

    ctx = mp.get_context("spawn")
    recv, send = ctx.Pipe(duplex=False)
    proc = ctx.Process(target=_solve_child, args=(send, args), daemon=True)
    proc.start()
    send.close()
    try:
        if not recv.poll(timeout):
            return {"state": "timeout", "n_interfaces": 0}
        try:
            kind, payload = recv.recv()
        except EOFError:
            return {"state": "failed", "error": "CRA process exited with code {}".format(
                proc.exitcode), "n_interfaces": 0}
    finally:
        recv.close()
        if proc.is_alive():
            proc.terminate()
        proc.join(5)
    if kind == "error":
        raise RuntimeError("CRA solve failed in the child process: " + payload)
    return payload


def run_cra(wall, nodes=None, held=(), allow=None):
    """Step 5: penalty CRA (or RBE, p["solver"] = "rbe") solve, course 0 fixed.

    nodes: the bricks to solve (default all; the construction-stage check in
    stages.py passes a partial wall).  held: bricks fixed like course 0 (held
    by a robot arm).  allow: tensile stress limit [Pa] (default f_t / SF).

    The solve is limited to p["cra_timeout"] seconds (0 = no limit, run in
    this process).  Returns dict(state = 'solved' | 'geometry' | 'failed' |
    'timeout', interfaces, ...).
    """
    p = wall.p
    nodes = list(wall.bricks()) if nodes is None else list(nodes)
    held = set(held)
    frames = []
    for b in nodes:
        o, x, y = wall.frame(b)
        frames.append([[c * MM for c in o], x, y])
    dims = [(wall.W * MM, b.length * MM, (wall.H + p["mortar_t"]) * MM) for b in nodes]
    supports = [n for n, b in enumerate(nodes) if b.k == 0 or b in held]
    keys = ("nmax", "tmax", "amin", "mu", "density", "solver", "rbe_backend")
    args = (frames, dims, supports, {k: p[k] for k in keys})
    if hasattr(wall, "cra_contacts"):
        contacts = wall.cra_contacts(nodes)
        massless = [n for n, b in enumerate(nodes) if wall.kinds[b] == "lintel"]
        dims = [(w, l, 1e-6 if n in massless else h) for n, (w, l, h) in enumerate(dims)]
        args = (frames, dims, supports, {k: p[k] for k in keys}, contacts, massless)
    if p["cra_timeout"] > 0:
        res = _solve_with_timeout(args, p["cra_timeout"])
    else:
        res = _solve(*args)

    out = {"state": res["state"], "n_interfaces": res.get("n_interfaces", 0), "interfaces": [],
           "solver": res.get("solver")}
    if res["state"] == "geometry":
        out["floating"] = [nodes[n] for n in res["floating"]]
    if res["state"] == "failed":
        out["error"] = res.get("error")
    if res["state"] != "solved":
        return out

    if allow is None:
        allow = p["f_t"] / p["SF"]
    rows = []
    for u, v, itfs in res["edges"]:
        bu, bv = nodes[u], nodes[v]
        upper, lower = (bu, bv) if wall.frame(bu)[0][2] > wall.frame(bv)[0][2] else (bv, bu)
        for itf in itfs:
            st = interface_stress(itf["points"], itf["origin"], itf["xaxis"], itf["yaxis"],
                                  itf["forces"])
            st["upper"], st["lower"] = upper, lower
            # f_t = 0 (dry stack): any tension fails, so the ratio is
            # infinite for a tensioned interface and 0 for one without tension
            if allow > 0:
                st["ratio"] = st["sigma_t"] / allow
            else:
                st["ratio"] = float("inf") if st["tensioned"] else 0.0
            st["fails"] = st["tensioned"] and st["ratio"] > 1.0
            rows.append(st)
    out["interfaces"] = rows
    return out
