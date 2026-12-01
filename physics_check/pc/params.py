"""Constants, parameter defaults and ``resolve_params``."""

from __future__ import division

MM = 0.001          # mm -> m
G = 9.81            # compas_cra loads are volume * density [kg]; * G -> N
TENSION_TOL = 1e-3  # corner tension below this [N] counts as none
EPS = 1e-9

DEFAULTS = {
    "brickL": 190.0,
    "brickW": 90.0,
    "brickH": 57.0,
    "mortar_t": 10.0,
    "head_joint": 15.0,
    "min_head": 5.0,
    "max_head": 25.0,
    "offset_distance": None,   # -> (brickL + head_joint) / 2
    "face_offset": 0.0,
    "close_gap": 0.0,          # sections (close.py): join section pieces and close a course into
                               # a ring across gaps up to this [mm]; 0 = off (longest piece as cut).
                               # Set it above the widest seam gap, below the narrowest opening
    "density": 1900.0,
    "mu": 0.84,
    "f_t": 0.2e6,
    "SF": 2.0,
    "max_overhang": None,      # -> brickW / 2
    "min_contact": 0.25,
    "min_balance": 10.0,       # brick centre at least this far inside its contact region [mm]
    "max_iter": 10,
    "move_step": 2.0,          # search step for the smallest-move search (QP clean-up) [mm]
    "max_move": 0.0,           # largest deviation from the fitted position [mm]; 0 = no limit
                               # (the QP clean-up and L1 then use brickL / 2 per move, see move_cap)
    "min_step": 1.0,           # smallest L1 move tried before flagging [mm]
    "slide_step": 5.0,         # overhang reduction for suspected sliding [mm]
    "l1_stack": True,          # L1 tension repair: move the failing brick together with every
                               # brick it carries (its load cone), so the wall above is pushed
                               # back as one piece; falls back to moving the brick alone when that
                               # makes a new L0 failure.  False = move the brick alone (old)
    "nmax": 10,                # CRA neighbours per block
    "tmax": 1e-5,              # CRA interface flatness tolerance [m]
    "amin": 1e-4,              # CRA minimum interface area [m2]
    "cra_timeout": 300.0,      # time limit per CRA solve [s]; 0 = no limit
    "solver": "rbe",           # L1 solver: "rbe" (Eq. 6, faster) or "cra_penalty" (Eq. 14)
    "rbe_backend": "clarabel", # rbe only: "clarabel" (convex QP solver; fast also when the wall
                               # needs tension) or "ipopt" (compas_cra default).  Falls back to
                               # ipopt when the clarabel package is not installed
    "qp_trust": 20.0,          # QP L0 repair: starting largest move per round [mm]
                               # (grows up to 4x after good rounds, halves after bad ones)
    "qp_max_iter": 50,         # QP L0 repair: rounds per call
    "max_rotation": 30.0,      # QP L0 repair: largest brick rotation from the course direction
                               # [deg]; 0 = bricks keep following the course
    "qp_smooth": 1.0,          # QP L0 repair: weight of (u_i - u_i+1)^2 between neighbours
    # Open courses above the base always use the bond layout (wall.place_bond):
    # each brick centred over a head joint of the course below, ends filled up
    # to the surface edge.
    "end_tol": 50.0,           # bond layout: largest distance of a course end from the surface
                               # edge [mm] before it is reported
    "end_overrun": 1.0,        # bond layout: an end-fill piece (full brick or half bat) may run
                               # past the surface edge by up to this [mm]; 0 = never past it
    "end_support": True,       # bond layout: an end-fill piece must bear on the course below by
                               # itself (min_contact, min_balance), else the fill is cut back from
                               # the edge (full -> half bat, or left out); False = old fill
    "end_max_cantilever": 0.0,  # bond layout (end_support) and corbels: how far an end piece may run
                               # past the end of its contact with the course below, along the
                               # course [mm]; 0 (or None) = no limit beyond balance (its centre
                               # stays min_balance inside its bearing, so at most brickL / 2 -
                               # min_balance; see cantilever_step)
    "corbel": True,            # openings (opening.py): a run of open courses under a closed one
                               # (a doorway head) is closed by corbelling: the jamb ends step into
                               # the opening, each course by at most end_max_cantilever, until a
                               # closing brick of the head ring spans the rest.  False = the head
                               # ring is laid by count over the open gap (it floats there)
    "corbel_gap": None,        # openings: widest gap the closing brick may span [mm];
                               # None -> (1 - min_contact) * brickL (its bearing (L - gap) >=
                               # min_contact * L)
    "bond_shift": 25.0,        # window walls: the bond bricks nearest a course end (jamb, free wall
                               # end, span over the opening) may sit off the joint below by up to
                               # this [mm] (tapering over 3 bricks) so the end closes with whole
                               # or half bricks; 0 = bond bricks stay centred on their joints
    "max_drop": 10,            # QP L0 repair: most bricks dropped per call where no position
                               # with enough contact exists (l0qp.py); 0 = never drop
    "stage_check": True,       # construction stages (stages.py): after L1, solve the wall after
                               # each finished course and list the bricks that need holding
    "stage_solver": "lp",      # "lp" = no-tension LP on the L0 contact polygons (fast, f_t = 0),
                               # "rbe" = compas_cra with p["solver"] (slow, uses stage_f_t)
    "stage_f_t": 0.0,          # tensile strength during construction [Pa] (wet mortar: 0)
    "stage_max_tries": 6,      # stages with several bricks to hold: most single bricks tried
                               # as the one held brick (one CRA solve each; stage_hold = "all")
    "stage_hold": "greedy",    # lp stages: which bricks to hold.  "greedy" = a minimal set,
                               # grown from the bricks held at the stage before (fast);
                               # "milp" = the fewest (MILP, can hit stage_milp_time on big
                               # walls); "all" = the upper brick of every tensioned interface
    "stage_milp_time": 30.0,   # time limit per stage of the "milp" hold search [s]
    "stage_fit": False,        # construction-aware fit (fit.clamp_paths): build the course
                               # lines so that, at every point, the courses above any course
                               # keep their centre over its bed while the wall goes up (the
                               # lean may not keep adding up in one direction)
    "stage_fit_margin": 10.0,  # stage_fit: the centre stays brickW / 2 - this inside the bed [mm]
}

SOLVERS = ("cra_penalty", "rbe")


def cantilever_step(p):
    """How far an end piece may step past the course below [mm]:
    end_max_cantilever, or with 0 (no limit) the balance limit brickL / 2 -
    min_balance, which wall._bears enforces through the balance check
    anyway.  Used where a step length is needed (corbel planning and corbel
    ends), so 0 means the same as in the end fill."""
    if p["end_max_cantilever"] > 0:
        return p["end_max_cantilever"]
    return max(0.0, 0.5 * p["brickL"] - p["min_balance"])


def move_cap(p):
    """Largest single move for the QP clean-up search and the L1 moves [mm]:
    max_move, or brickL / 2 when max_move is 0 (no limit)."""
    return p["max_move"] if p["max_move"] > 0 else 0.5 * p["brickL"]


def parse_param_args(items):
    """Command-line overrides ["name=value", ...] -> {name: value}.

    The value is read as JSON when it parses (30, 2.5, true, null), else kept
    as text (rbe).  Raises ValueError on a missing "=" or an unknown name, so
    a typo stops the run instead of being ignored."""
    import json
    out = {}
    for item in items or ():
        name, sep, text = item.partition("=")
        name = name.strip()
        if not sep or not name:
            raise ValueError("--param needs name=value, got {!r}".format(item))
        if name not in DEFAULTS:
            raise ValueError("unknown parameter {!r} (see physics_check/pc/params.py)".format(name))
        text = text.strip()
        try:
            out[name] = json.loads(text)
        except ValueError:
            out[name] = text
    return out


def resolve_params(given):
    """Fill defaults and the derived defaults."""
    p = dict(DEFAULTS)
    for k, v in (given or {}).items():
        if v is not None:
            p[k] = v
    for k in ("brickL", "brickW", "brickH", "mortar_t", "head_joint", "min_head",
              "max_head", "face_offset", "close_gap", "density", "mu", "f_t", "SF", "min_contact", "min_balance",
              "move_step", "min_step", "slide_step", "tmax", "amin", "cra_timeout", "qp_trust",
              "max_rotation", "qp_smooth", "end_tol", "end_overrun", "stage_f_t",
              "stage_milp_time", "stage_fit_margin", "bond_shift"):
        p[k] = float(p[k])
    for k in ("max_iter", "nmax", "qp_max_iter", "max_drop", "stage_max_tries"):
        p[k] = int(p[k])
    for k in ("stage_check", "stage_fit"):
        if isinstance(p[k], str):
            p[k] = p[k].strip().lower() not in ("0", "false", "no", "off", "")
        p[k] = bool(p[k])
    p["stage_hold"] = str(p["stage_hold"]).strip().lower()
    if p["stage_hold"] not in ("greedy", "milp", "all"):
        raise ValueError("stage_hold must be greedy, milp or all, got {!r}".format(p["stage_hold"]))
    for k in ("end_support", "corbel", "l1_stack"):
        if isinstance(p[k], str):
            p[k] = p[k].strip().lower() not in ("0", "false", "no", "off", "")
        p[k] = bool(p[k])
    p["stage_solver"] = str(p["stage_solver"]).strip().lower()
    if p["stage_solver"] not in ("lp", "rbe"):
        raise ValueError("stage_solver must be lp or rbe, got {!r}".format(p["stage_solver"]))
    if p["offset_distance"] is None:
        p["offset_distance"] = 0.5 * (p["brickL"] + p["head_joint"])
    if p["max_overhang"] is None:
        p["max_overhang"] = 0.5 * p["brickW"]
    if p["max_move"] is None or p["max_move"] < 0:
        p["max_move"] = 0.0
    if p["end_max_cantilever"] is None or p["end_max_cantilever"] < 0:
        p["end_max_cantilever"] = 0.0          # no limit (cantilever_step)
    if p["corbel_gap"] is None:
        p["corbel_gap"] = (1.0 - p["min_contact"]) * p["brickL"]
    for k in ("offset_distance", "max_overhang", "max_move", "end_max_cantilever", "corbel_gap"):
        p[k] = float(p[k])
    p["solver"] = str(p["solver"]).strip().lower()
    p["rbe_backend"] = str(p["rbe_backend"]).strip().lower()
    if p["rbe_backend"] not in ("clarabel", "ipopt"):
        raise ValueError("rbe_backend must be clarabel or ipopt, got {!r}".format(p["rbe_backend"]))
    if p["solver"] not in SOLVERS:
        raise ValueError("solver must be one of {}, got {!r}".format(", ".join(SOLVERS), p["solver"]))
    return p
