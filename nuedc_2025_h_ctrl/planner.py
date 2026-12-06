#!/usr/bin/env python3
"""Dynamic 9x7 full-coverage path planner with 3-cell NFZ avoidance and 45-degree landing.

Generates a cardinal 4-neighbor coverage path starting at A9B1 that:
1. Covers all 60 allowed cells while never entering or diagonally cutting the 3-cell NFZ.
2. Minimizes total steps, revisits, and turns via multi-strategy Warnsdorff + snake search.
3. Automatically chooses a collision-free 45-degree landing approach point at horizontal
   distance 1.20m from A9B1 (altitude 1.20m) and appends a discretized 45.0-degree
   glide-slope descent to (0, 0, 0).
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Callable, Iterable, Sequence, Tuple

from grid_model import (
    CELL_SIZE_M,
    COLS,
    CRUISE_ALT_M,
    ROWS,
    TAKEOFF_CELL,
    Cell,
    Point3D,
    all_cells,
    cell_to_enu,
    cell_to_ned,
    format_cell,
    parse_cell,
    segment_hits_nfz_ned,
    validate_nfz,
)

DIRS: tuple[Cell, ...] = ((-1, 0), (1, 0), (0, 1), (0, -1))  # W, E, N, S


@dataclass(frozen=True)
class Waypoint3D:
    north: float
    east: float
    down: float
    phase: str  # "takeoff" | "patrol" | "approach_transit" | "approach_align" | "landing_45"
    cell: str | None = None


@dataclass(frozen=True)
class MissionPlan:
    nfz_cells: list[str]
    patrol_cells: list[str]
    approach_transit_cells: list[str]
    approach_direction: str  # "west" or "north"
    approach_point_ned: Point3D
    waypoints_ned: list[Waypoint3D]
    patrol_steps: int
    total_grid_steps: int
    turn_count: int
    estimated_path_length_m: float


def _neighbors(cell: Cell, allowed: frozenset[Cell]) -> list[Cell]:
    c, r = cell
    out = []
    for dc, dr in DIRS:
        nxt = (c + dc, r + dr)
        if nxt in allowed:
            out.append(nxt)
    return out


def bfs_shortest_path(start: Cell, goal: Cell, allowed: frozenset[Cell]) -> list[Cell]:
    """Shortest 4-neighbor path from start to goal (inclusive) within allowed cells."""
    if start == goal:
        return [start]
    q = deque([start])
    parent: dict[Cell, Cell | None] = {start: None}
    while q:
        cur = q.popleft()
        for nxt in _neighbors(cur, allowed):
            if nxt not in parent:
                parent[nxt] = cur
                if nxt == goal:
                    path = [goal]
                    p = cur
                    while p is not None:
                        path.append(p)
                        p = parent[p]
                    path.reverse()
                    return path
                q.append(nxt)
    raise RuntimeError(f"No collision-free path from {start} to {goal}")


def _bfs_to_nearest_unvisited(
    start: Cell,
    unvisited: set[Cell],
    allowed: frozenset[Cell],
    tie_key: Callable[[Cell], tuple],
) -> list[Cell]:
    """Find shortest path from start to an unvisited cell, breaking distance ties via tie_key."""
    q = deque([(start, 0)])
    parent: dict[Cell, Cell | None] = {start: None}
    best_dist: int | None = None
    candidates: list[Cell] = []

    while q:
        cur, dist = q.popleft()
        if best_dist is not None and dist > best_dist:
            break
        if cur in unvisited and cur != start:
            best_dist = dist
            candidates.append(cur)
            continue
        for nxt in _neighbors(cur, allowed):
            if nxt not in parent:
                parent[nxt] = cur
                q.append((nxt, dist + 1))

    if not candidates:
        raise RuntimeError("Graph disconnected: unreachable unvisited cells")
    target = min(candidates, key=tie_key)
    path = [target]
    p = parent[target]
    while p is not None:
        path.append(p)
        p = parent[p]
    path.reverse()
    return path


def _count_turns(path: Sequence[Cell]) -> int:
    turns = 0
    for i in range(2, len(path)):
        d1 = (path[i - 1][0] - path[i - 2][0], path[i - 1][1] - path[i - 2][1])
        d2 = (path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        if d1 != d2:
            turns += 1
    return turns


def _warnsdorff_cover(
    allowed: frozenset[Cell],
    dir_order: tuple[Cell, ...],
    prefer_straight: bool,
    boundary_bias: Callable[[Cell], float],
) -> list[Cell]:
    """Greedy Warnsdorff + turn/boundary-biased full-coverage walk with BFS bridging."""
    path: list[Cell] = [TAKEOFF_CELL]
    visited: set[Cell] = {TAKEOFF_CELL}
    unvisited: set[Cell] = set(allowed) - visited
    prev_dir: Cell | None = None
    dir_rank = {d: i for i, d in enumerate(dir_order)}

    while unvisited:
        cur = path[-1]
        unv_nbrs = [n for n in _neighbors(cur, allowed) if n in unvisited]
        if unv_nbrs:
            def score(nxt: Cell) -> tuple:
                # Warnsdorff degree: number of unvisited neighbors of nxt
                deg = sum(1 for nn in _neighbors(nxt, allowed) if nn in unvisited and nn != nxt)
                step_dir = (nxt[0] - cur[0], nxt[1] - cur[1])
                turn_pen = 0 if (prefer_straight and prev_dir is not None and step_dir == prev_dir) else 1
                # Avoid creating degree-1 dead pockets when deg == 0 is only allowed on final cell
                dead_pen = 1 if (deg == 0 and len(unvisited) > 1) else 0
                return (dead_pen, deg, turn_pen, boundary_bias(nxt), dir_rank[step_dir])

            nxt = min(unv_nbrs, key=score)
            prev_dir = (nxt[0] - cur[0], nxt[1] - cur[1])
            path.append(nxt)
            visited.add(nxt)
            unvisited.remove(nxt)
        else:
            def tie_key(cand: Cell) -> tuple:
                deg = sum(1 for nn in _neighbors(cand, allowed) if nn in unvisited and nn != cand)
                return (deg, boundary_bias(cand), cand[0], cand[1])

            bridge = _bfs_to_nearest_unvisited(cur, unvisited, allowed, tie_key)
            for step in bridge[1:]:
                prev_dir = (step[0] - path[-1][0], step[1] - path[-1][1])
                path.append(step)
                visited.add(step)
                unvisited.discard(step)
    return path


def _snake_cover(allowed: frozenset[Cell], horizontal: bool, reverse_primary: bool) -> list[Cell]:
    """Deterministic boustrophedon (snake) traversal stitched via BFS around NFZ."""
    ordered: list[Cell] = []
    if horizontal:
        rows = list(range(ROWS))
        if reverse_primary:
            rows.reverse()
        for idx, r in enumerate(rows):
            # Start from col 8 on row 0 when moving bottom-up
            cols = list(range(COLS - 1, -1, -1)) if (idx % 2 == 0) else list(range(COLS))
            for c in cols:
                if (c, r) in allowed:
                    ordered.append((c, r))
    else:
        cols = list(range(COLS - 1, -1, -1))
        if reverse_primary:
            cols.reverse()
        for idx, c in enumerate(cols):
            rows = list(range(ROWS)) if (idx % 2 == 0) else list(range(ROWS - 1, -1, -1))
            for r in rows:
                if (c, r) in allowed:
                    ordered.append((c, r))

    path: list[Cell] = [TAKEOFF_CELL]
    visited: set[Cell] = {TAKEOFF_CELL}
    for target in ordered:
        if target in visited:
            continue
        seg = bfs_shortest_path(path[-1], target, allowed)
        for step in seg[1:]:
            path.append(step)
            visited.add(step)
    return path


def select_landing_approach(
    nfz: frozenset[Cell],
    cruise_alt: float = CRUISE_ALT_M,
) -> tuple[str, Cell, Point3D]:
    """Select a safe 45-degree landing approach corridor at horizontal distance == cruise_alt.

    At cruise_alt = 1.20m:
      - West corridor along row B1: approach at (north=0.0, east=-1.20, down=-1.20),
        anchor cell A7B1=(6, 0). Corridor traverses A7B1 -> A8B1 -> A9B1.
      - North corridor along col A9: approach at (north=+1.20, east=0.0, down=-1.20),
        anchor cell A9B3=(8, 2). Corridor traverses A9B3 -> A9B2 -> A9B1.

    Prefers corridors with >= 0.25m extra buffer from NFZ, falling back to exact
    collision-free check (guaranteed at least one corridor is NFZ-free for every
    valid 3-cell rectangular NFZ).
    """
    # Exact anchor cell containing horizontal distance = cruise_alt (for 1.20m -> 2 cells = 1.0m center, 1.25m outer edge)
    anchor_idx = int(round(cruise_alt / CELL_SIZE_M))
    anchor_idx = max(1, min(anchor_idx, 5))

    candidates = [
        (
            "west",
            (8 - anchor_idx, 0),
            (0.0, -cruise_alt, -cruise_alt),
            {(8 - k, 0) for k in range(1, anchor_idx + 1)},
            {(8 - k, 0) for k in range(1, min(8, anchor_idx + 2))},
        ),
        (
            "north",
            (8, anchor_idx),
            (cruise_alt, 0.0, -cruise_alt),
            {(8, k) for k in range(1, anchor_idx + 1)},
            {(8, k) for k in range(1, min(ROWS, anchor_idx + 2))},
        ),
    ]

    # Pass 1: corridor clear with extra buffer cell beyond approach point
    for name, anchor, pt_ned, req_cells, buf_cells in candidates:
        if (
            not (buf_cells & nfz)
            and not segment_hits_nfz_ned((pt_ned[0], pt_ned[1]), (0.0, 0.0), nfz, margin=0.04)
        ):
            return (name, anchor, pt_ned)

    # Pass 2: exact collision-free corridor
    for name, anchor, pt_ned, req_cells, _ in candidates:
        if (
            not (req_cells & nfz)
            and not segment_hits_nfz_ned((pt_ned[0], pt_ned[1]), (0.0, 0.0), nfz, margin=0.02)
        ):
            return (name, anchor, pt_ned)

    raise RuntimeError(f"No NFZ-free 45-degree landing corridor found for NFZ={nfz}")


def plan_mission(
    nfz_codes: Sequence[str],
    cruise_alt: float = CRUISE_ALT_M,
    landing_steps: int = 12,
) -> MissionPlan:
    """Compute a complete 2025 NUEDC Problem H mission plan."""
    if not math.isfinite(cruise_alt) or not (1.10 <= cruise_alt <= 1.30):
        raise ValueError(
            f"cruise_alt must be finite and within 1.10..1.30 m (120+/-10 cm), got {cruise_alt}"
        )
    if not isinstance(landing_steps, int) or landing_steps < 2:
        raise ValueError(f"landing_steps must be an integer >= 2, got {landing_steps}")

    nfz_cells_raw = [parse_cell(c) for c in nfz_codes]
    nfz = validate_nfz(nfz_cells_raw)
    allowed = frozenset(c for c in all_cells() if c not in nfz)

    # Verify full 60-cell connectivity
    reachable = set()
    q = deque([TAKEOFF_CELL])
    reachable.add(TAKEOFF_CELL)
    while q:
        u = q.popleft()
        for v in _neighbors(u, allowed):
            if v not in reachable:
                reachable.add(v)
                q.append(v)
    if len(reachable) != len(allowed):
        raise RuntimeError(f"Allowed grid disconnected: {len(reachable)}/{len(allowed)} reachable")

    approach_dir, approach_anchor, approach_pt_ned = select_landing_approach(nfz, cruise_alt)

    # Generate multiple candidate full-coverage routes and pick the globally best one
    dir_orders: list[tuple[Cell, ...]] = [
        ((-1, 0), (0, 1), (1, 0), (0, -1)),
        ((0, 1), (-1, 0), (0, -1), (1, 0)),
        ((-1, 0), (0, -1), (1, 0), (0, 1)),
        ((0, 1), (1, 0), (0, -1), (-1, 0)),
    ]
    biases: list[Callable[[Cell], float]] = [
        lambda p: min(p[0], COLS - 1 - p[0], p[1], ROWS - 1 - p[1]),
        lambda p: float(p[1]),
        lambda p: float(COLS - 1 - p[0]),
        lambda p: 0.0,
    ]

    candidates: list[list[Cell]] = [
        _snake_cover(allowed, horizontal=True, reverse_primary=False),
        _snake_cover(allowed, horizontal=False, reverse_primary=False),
    ]
    for d_ord in dir_orders:
        for bias in biases:
            candidates.append(_warnsdorff_cover(allowed, d_ord, True, bias))

    best_patrol: list[Cell] | None = None
    best_transit: list[Cell] | None = None
    best_cost: tuple[int, int, int] | None = None

    for patrol in candidates:
        transit = bfs_shortest_path(patrol[-1], approach_anchor, allowed)
        patrol_steps = len(patrol) - 1
        total_steps = patrol_steps + (len(transit) - 1)
        turns = _count_turns(patrol + transit[1:])
        # Primary: minimize patrol steps; secondary: total steps incl. landing transit; tertiary: turns
        cost = (patrol_steps, total_steps, turns)
        if best_cost is None or cost < best_cost:
            best_cost = cost
            best_patrol = patrol
            best_transit = transit

    assert best_patrol is not None and best_transit is not None

    # Build 3D NED waypoints
    waypoints: list[Waypoint3D] = []
    # Takeoff vertical climb at A9B1
    n0, e0, d0 = cell_to_ned(TAKEOFF_CELL, cruise_alt)
    waypoints.append(Waypoint3D(n0, e0, d0, phase="takeoff", cell=format_cell(TAKEOFF_CELL)))

    # Patrol waypoints (skip index 0 since already at A9B1 cruise)
    for cell in best_patrol[1:]:
        n, e, d = cell_to_ned(cell, cruise_alt)
        waypoints.append(Waypoint3D(n, e, d, phase="patrol", cell=format_cell(cell)))

    # Collision-free transit from last patrol cell to approach anchor cell
    for cell in best_transit[1:]:
        n, e, d = cell_to_ned(cell, cruise_alt)
        waypoints.append(Waypoint3D(n, e, d, phase="approach_transit", cell=format_cell(cell)))

    # Fine align to exact 1.20m horizontal distance approach point
    ap_n, ap_e, ap_d = approach_pt_ned
    if math.hypot(ap_n - waypoints[-1].north, ap_e - waypoints[-1].east) > 1e-4:
        waypoints.append(Waypoint3D(ap_n, ap_e, ap_d, phase="approach_align", cell=format_cell(approach_anchor)))

    # 45-degree pitch-down glide slope from approach point straight to (0, 0, 0)
    for step in range(1, landing_steps + 1):
        frac = step / landing_steps
        ln = ap_n * (1.0 - frac)
        le = ap_e * (1.0 - frac)
        ld = ap_d * (1.0 - frac)
        waypoints.append(
            Waypoint3D(
                round(ln, 4),
                round(le, 4),
                round(ld, 4),
                phase="landing_45",
                cell="A9B1" if step == landing_steps else None,
            )
        )

    # Compute total 3D path length (including initial 1.2m takeoff climb)
    total_len = cruise_alt
    for i in range(1, len(waypoints)):
        a, b = waypoints[i - 1], waypoints[i]
        total_len += math.sqrt(
            (b.north - a.north) ** 2 + (b.east - a.east) ** 2 + (b.down - a.down) ** 2
        )

    return MissionPlan(
        nfz_cells=[format_cell(c) for c in sorted(nfz)],
        patrol_cells=[format_cell(c) for c in best_patrol],
        approach_transit_cells=[format_cell(c) for c in best_transit],
        approach_direction=approach_dir,
        approach_point_ned=approach_pt_ned,
        waypoints_ned=waypoints,
        patrol_steps=len(best_patrol) - 1,
        total_grid_steps=(len(best_patrol) - 1) + (len(best_transit) - 1),
        turn_count=_count_turns(best_patrol + best_transit[1:]),
        estimated_path_length_m=round(total_len, 2),
    )


def plot_plan(plan: MissionPlan, out_png: Path) -> None:
    """Render a crisp 2D top-down visualization of the planned 9x7 route using PIL."""
    from PIL import Image, ImageDraw

    scale = 100  # 100 px per cell -> 900x700 grid + margins
    margin = 70
    w = COLS * scale + 2 * margin
    h = ROWS * scale + 2 * margin + 40
    img = Image.new("RGB", (w, h), (248, 249, 250))
    draw = ImageDraw.Draw(img)

    def cell_rect(c: int, r: int) -> tuple[int, int, int, int]:
        x0 = margin + c * scale
        y0 = margin + (ROWS - 1 - r) * scale
        return (x0, y0, x0 + scale, y0 + scale)

    def ned_to_px(north: float, east: float) -> tuple[int, int]:
        col_f = east / CELL_SIZE_M + 8.0
        row_f = north / CELL_SIZE_M
        x = int(round(margin + (col_f + 0.5) * scale))
        y = int(round(margin + (ROWS - 0.5 - row_f) * scale))
        return (x, y)

    nfz_set = {parse_cell(c) for c in plan.nfz_cells}
    for c in range(COLS):
        for r in range(ROWS):
            rect = cell_rect(c, r)
            fill = (180, 180, 180) if (c, r) in nfz_set else (255, 255, 255)
            draw.rectangle(rect, fill=fill, outline=(190, 195, 200), width=2)
            draw.text((rect[0] + 6, rect[1] + 6), format_cell((c, r)), fill=(130, 135, 140))

    # Top and right 1.8cm black reference lines
    draw.line([(margin, margin), (margin + COLS * scale, margin)], fill=(20, 20, 20), width=5)
    draw.line(
        [(margin + COLS * scale, margin), (margin + COLS * scale, margin + ROWS * scale)],
        fill=(20, 20, 20),
        width=5,
    )

    # Red takeoff circle at A9B1
    tx, ty = ned_to_px(0.0, 0.0)
    r_px = int(0.42 * scale)
    draw.ellipse([tx - r_px, ty - r_px, tx + r_px, ty + r_px], fill=(245, 180, 180), outline=(210, 30, 30), width=3)

    # Draw patrol polyline (blue)
    patrol_pts = [ned_to_px(*cell_to_ned(parse_cell(c))[:2]) for c in plan.patrol_cells]
    draw.line(patrol_pts, fill=(30, 110, 220), width=5)

    # Draw transit polyline (orange)
    transit_pts = [ned_to_px(*cell_to_ned(parse_cell(c))[:2]) for c in plan.approach_transit_cells]
    ap_px = ned_to_px(plan.approach_point_ned[0], plan.approach_point_ned[1])
    if len(transit_pts) >= 2:
        draw.line(transit_pts, fill=(235, 145, 20), width=4)
    draw.line([transit_pts[-1], ap_px], fill=(235, 145, 20), width=4)

    # Draw 45-degree landing glide path (green)
    draw.line([ap_px, (tx, ty)], fill=(25, 165, 75), width=6)
    draw.ellipse([ap_px[0] - 9, ap_px[1] - 9, ap_px[0] + 9, ap_px[1] + 9], fill=(25, 165, 75), outline=(10, 80, 30), width=2)

    title = (
        f"2025 NUEDC H Plan | NFZ={','.join(plan.nfz_cells)} | "
        f"Patrol={plan.patrol_steps} steps | Total={plan.total_grid_steps} steps | "
        f"Turns={plan.turn_count} | 45deg={plan.approach_direction} | Len={plan.estimated_path_length_m}m"
    )
    draw.text((margin, h - 34), title, fill=(20, 20, 20))

    out_png.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_png)


def main() -> None:
    parser = argparse.ArgumentParser(description="2025 NUEDC Problem H 9x7 Coverage Path Planner")
    parser.add_argument("--nfz", nargs=3, default=["A3B3", "A4B3", "A5B3"], help="3 NFZ cell codes")
    parser.add_argument("--alt", type=float, default=CRUISE_ALT_M, help="Cruise altitude in meters (default 1.20)")
    parser.add_argument("--json", type=Path, default=None, help="Output JSON mission plan path")
    parser.add_argument("--plot", type=Path, default=None, help="Output PNG visualization path")
    args = parser.parse_args()

    plan = plan_mission(args.nfz, cruise_alt=args.alt)
    print(
        f"Planned NFZ={plan.nfz_cells}: patrol_steps={plan.patrol_steps}, "
        f"total_grid_steps={plan.total_grid_steps}, turns={plan.turn_count}, "
        f"approach={plan.approach_direction} {plan.approach_point_ned}, "
        f"length={plan.estimated_path_length_m}m"
    )
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(asdict(plan), indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"Saved JSON plan: {args.json}")
    if args.plot:
        plot_plan(plan, args.plot)
        print(f"Saved PNG plot: {args.plot}")


if __name__ == "__main__":
    main()
