"""Overlay the fitted brick wall from a physics_check result JSON.

The result written by ``physics_check.py run`` already contains every brick
as a frame [origin, xaxis, yaxis] in mm (X = across the wall / brickW,
Y = along the course / brickL, Z = up), the brick's own length (half bricks
at open-course ends are brickL / 2) and its status. This module turns that
into pyvista meshes:

- one box per brick, grouped into one mesh per status so the wall can be
  colored by status (passed / moved / flagged / failed);
- one mesh of markers at interfaces that need tension or fail the stress
  check.

The wall is a *snapshot* of the last analysis, in the same coordinate
system as the surface it was fitted to -- it does not follow live CP edits.
That is the point: after you drag the surface, the offset between it and
the wall shows how far the design has drifted from the last checked fit.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pyvista as pv

STATUS_COLORS = {
    "custom": "teal",
    "lintel": "slateblue",
    "passed": "peru",
    "moved": "orange",
    "flagged": "red",
    "failed": "darkred",
}
MARKER_COLOR = "red"
# What each colour means, in the order the GUI legend lists them.  A moved,
# flagged or failed brick shows that status colour even if it is a cut piece.
LEGEND = [
    ("passed", "Passes the checks"),
    ("custom", "Cut piece at a window jamb"),
    ("moved", "Moved by the repair (passes)"),
    ("flagged", "Flagged: L0 could not fix it"),
    ("failed", "Failed: fails L0 or L1 at the end"),
    ("lintel", "Lintel over the window"),
]
MARKER_LABEL = "Joint that needs tension or is over the stress limit"
HOLD_COLOR = "magenta"
HOLD_LABEL = "Must be held while building (label: stages, i.e. courses laid)"
HOLD_SCALE = 1.06   # hold highlight box, a little larger than the brick so it shows around it


def load_result(path: str | Path) -> dict:
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)


def _brick_mesh(result: dict, brick: dict, scale: float = 1.0) -> pv.PolyData:
    origin = np.asarray(brick["frame"][0], dtype=float)
    xax = np.asarray(brick["frame"][1], dtype=float)
    yax = np.asarray(brick["frame"][2], dtype=float)
    zax = np.cross(xax, yax)
    w = float(result["brickW"]) * scale
    length = float(brick.get("length", result["brickL"])) * scale
    h = float(result["brickH"]) * scale
    box = pv.Box((-w / 2, w / 2, -length / 2, length / 2, -h / 2, h / 2))
    t = np.eye(4)
    t[:3, :3] = np.column_stack([xax, yax, zax])
    t[:3, 3] = origin
    box.transform(t, inplace=True)
    return box


def build_wall_meshes(result: dict) -> list[tuple[str, pv.PolyData]]:
    """One (status, mesh) pair per brick status present in the result."""
    groups: dict[str, list[pv.PolyData]] = {}
    for brick in result.get("bricks", []):
        if brick.get("hidden", False):
            continue
        key = brick.get("kind") if brick["status"] == "passed" and brick.get("kind") in ("custom", "lintel") else brick["status"]
        groups.setdefault(key, []).append(_brick_mesh(result, brick))
    return [(status, pv.merge(parts)) for status, parts in groups.items()]


def interface_markers(result: dict) -> pv.PolyData | None:
    """Points at interfaces that need tension or fail the stress check."""
    ints = [
        i
        for i in result.get("interfaces", [])
        if i.get("tensioned") or i.get("fails")
    ]
    if not ints:
        return None
    pts = np.array([i["centroid"] for i in ints], dtype=float)
    return pv.PolyData(pts)


def held_bricks(result: dict) -> list[tuple[dict, str]]:
    """Bricks the construction-stage check says must be held while the wall
    is built, as (brick, stages) with stages like "16-17, 22-end": the
    stages (courses 0..K laid) during which the brick needs holding.  Empty
    when the result has no stage check or nothing needs holding."""
    holds = ((result.get("stages") or {}).get("holds")) or []
    spans: dict[tuple[int, int], list[str]] = {}
    for h in holds:
        k, i = h["brick"]
        to = "end" if h.get("to") is None else str(h["to"])
        spans.setdefault((k, i), []).append(str(h["from"]) if to == str(h["from"]) else f"{h['from']}-{to}")
    by_key = {(b["course"], b["index"]): b for b in result.get("bricks", [])}
    return [(by_key[key], ", ".join(s)) for key, s in sorted(spans.items()) if key in by_key]


def hold_mesh(result: dict) -> tuple[pv.PolyData, np.ndarray, list[str]] | None:
    """(highlight boxes, label points, labels) for the bricks to hold, or
    None when there are none."""
    held = held_bricks(result)
    if not held:
        return None
    boxes = pv.merge([_brick_mesh(result, b, HOLD_SCALE) for b, _s in held])
    up = 0.5 * float(result["brickH"]) + 20.0
    pts = np.array([np.asarray(b["frame"][0], dtype=float) + [0.0, 0.0, up] for b, _s in held])
    labels = [f"hold {s}" for _b, s in held]
    return boxes, pts, labels


def hold_summary(result: dict) -> str:
    """One line on the bricks to hold, for the status bar."""
    held = held_bricks(result)
    if not held:
        return "no brick needs holding while building" if result.get("stages") else ""
    arms = (result.get("stages") or {}).get("max_arms", 0)
    names = ", ".join(f"{b['course']}/{b['index']} (stages {s})" for b, s in held[:6])
    more = f" and {len(held) - 6} more" if len(held) > 6 else ""
    return f"{len(held)} brick(s) to hold while building, at most {arms} at once: {names}{more}"


def result_summary(result: dict, path: str | Path) -> str:
    n = len(result.get("bricks", []))
    qualifier = " · assumed concealed lintel" if any(o.get("lintel") for o in result.get("openings", [])) else ""
    if result.get("use_cra") is False:
        state = "GEOMETRY PASS" if result.get("l0_pass") else "GEOMETRY FAIL"
        return f"{Path(path).stem}: {n} elements, {state} (equilibrium not checked){qualifier}"
    ok = result.get("ok")
    state = "PASS" if ok else "FAIL"
    l1 = result.get("l1_state", "?")
    return f"{Path(path).stem}: {n} elements, {state} (L1 {l1}){qualifier}"


def find_latest_result(root: Path) -> Path | None:
    """Newst *_result.json under <root>/results (or root itself)."""
    candidates: list[Path] = []
    for base in (root / "results", root):
        if base.is_dir():
            candidates += [p for p in base.glob("*_result.json") if p.is_file()]
            candidates += [p for p in base.glob("ai_*/*_result.json") if p.is_file()]
    if not candidates:
        return None
    return max(candidates, key=lambda p: p.stat().st_mtime)
