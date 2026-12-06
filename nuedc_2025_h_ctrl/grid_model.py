"""Grid geometry and ENU/NED coordinate transforms for 2025 NUEDC Problem H.

Shared coordinate convention (must match Gazebo world & PX4 SITL):
- Patrol zone: 4.5m x 3.5m divided into 9 columns (A1..A9 -> col=0..8, West->East)
  and 7 rows (B1..B7 -> row=0..6, South->North), cell size 0.5m x 0.5m.
- Takeoff zone: A9B1 -> (col=8, row=0).
- World Origin (0, 0, 0) = center of A9B1.
- Gazebo ENU:
    x_enu = (col - 8) * 0.5   in [-4.0, 0.0]
    y_enu = row * 0.5         in [0.0, +3.0]
    z_enu = +alt              (default cruise +1.20m)
- PX4 Local NED (spawn aligned at A9B1):
    north = y_enu = row * 0.5
    east  = x_enu = (col - 8) * 0.5
    down  = -alt              (default cruise -1.20m)
"""

from __future__ import annotations

import math
from typing import Iterable, Optional, Sequence, Tuple

COLS = 9
ROWS = 7
CELL_SIZE_M = 0.5
HALF_CELL_M = CELL_SIZE_M * 0.5
CRUISE_ALT_M = 1.20
TAKEOFF_CELL: Tuple[int, int] = (8, 0)  # A9B1
TAKEOFF_RADIUS_M = 0.21

Cell = Tuple[int, int]
Point3D = Tuple[float, float, float]


def parse_cell(code: str) -> Cell:
    """Parse cell code like 'A3B5' into (col, row) zero-based indices."""
    s = code.strip().upper()
    if len(s) != 4 or s[0] != "A" or s[2] != "B" or not (s[1].isdigit() and s[3].isdigit()):
        raise ValueError(f"Invalid cell code '{code}': expected format A1B1..A9B7")
    col = int(s[1]) - 1
    row = int(s[3]) - 1
    if not (0 <= col < COLS and 0 <= row < ROWS):
        raise ValueError(f"Cell '{code}' out of bounds (A1..A{COLS}, B1..B{ROWS})")
    return (col, row)


def format_cell(cell: Cell) -> str:
    """Format (col, row) zero-based indices into 'AnBm' cell code."""
    col, row = cell
    if not (0 <= col < COLS and 0 <= row < ROWS):
        raise ValueError(f"Cell {cell} out of bounds")
    return f"A{col + 1}B{row + 1}"


def all_cells() -> list[Cell]:
    return [(c, r) for r in range(ROWS) for c in range(COLS)]


def cell_to_enu(cell: Cell, z: float = CRUISE_ALT_M) -> Point3D:
    col, row = cell
    return ((col - 8) * CELL_SIZE_M, row * CELL_SIZE_M, float(z))


def cell_to_ned(cell: Cell, alt: float = CRUISE_ALT_M) -> Point3D:
    x_enu, y_enu, z_enu = cell_to_enu(cell, alt)
    return (y_enu, x_enu, -z_enu)


def enu_to_ned(x_enu: float, y_enu: float, z_enu: float) -> Point3D:
    return (y_enu, x_enu, -z_enu)


def ned_to_enu(north: float, east: float, down: float) -> Point3D:
    return (east, north, -down)


def ned_to_cell(north: float, east: float) -> Optional[Cell]:
    """Return the grid cell containing (north, east), or None if outside patrol zone."""
    col = int(math.floor((east + 4.25) / CELL_SIZE_M))
    row = int(math.floor((north + 0.25) / CELL_SIZE_M))
    if 0 <= col < COLS and 0 <= row < ROWS:
        return (col, row)
    return None


def validate_nfz(cells: Sequence[Cell]) -> frozenset[Cell]:
    """Validate a 2025 H no-fly zone: 3 consecutive cells in a row or column, excluding A9B1."""
    unique = set(cells)
    if len(cells) != 3 or len(unique) != 3:
        raise ValueError(f"NFZ must consist of exactly 3 distinct cells, got {cells}")
    for c, r in unique:
        if not (0 <= c < COLS and 0 <= r < ROWS):
            raise ValueError(f"NFZ cell {(c, r)} is out of bounds")
    if TAKEOFF_CELL in unique:
        raise ValueError("NFZ cannot include the takeoff cell A9B1")

    cols = sorted(c for c, _ in unique)
    rows = sorted(r for _, r in unique)
    same_row = len(set(rows)) == 1 and cols == [cols[0], cols[0] + 1, cols[0] + 2]
    same_col = len(set(cols)) == 1 and rows == [rows[0], rows[0] + 1, rows[0] + 2]
    if not (same_row or same_col):
        raise ValueError(
            f"NFZ cells {[format_cell(x) for x in cells]} must be 3 consecutive cells "
            "forming a horizontal or vertical rectangle"
        )
    return frozenset(unique)


def all_valid_nfzs() -> list[tuple[Cell, Cell, Cell]]:
    """Enumerate every valid 3-cell horizontal and vertical NFZ on the 9x7 grid."""
    result: list[tuple[Cell, Cell, Cell]] = []
    # Horizontal 3-cell strips
    for r in range(ROWS):
        for c in range(COLS - 2):
            triple = ((c, r), (c + 1, r), (c + 2, r))
            if TAKEOFF_CELL not in triple:
                result.append(triple)
    # Vertical 3-cell strips
    for c in range(COLS):
        for r in range(ROWS - 2):
            triple = ((c, r), (c, r + 1), (c, r + 2))
            if TAKEOFF_CELL not in triple:
                result.append(triple)
    return result


def _segment_intersects_aabb_2d(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
) -> bool:
    """Liang-Barsky 2D segment-AABB intersection test."""
    x0, y0 = p0
    dx = p1[0] - x0
    dy = p1[1] - y0
    tmin = 0.0
    tmax = 1.0
    for p, q in (
        (-dx, x0 - xmin),
        (dx, xmax - x0),
        (-dy, y0 - ymin),
        (dy, ymax - y0),
    ):
        if abs(p) < 1e-12:
            if q < 0.0:
                return False
        else:
            t = q / p
            if p < 0.0:
                if t > tmax:
                    return False
                if t > tmin:
                    tmin = t
            else:
                if t < tmin:
                    return False
                if t < tmax:
                    tmax = t
    return tmin <= tmax


def segment_hits_nfz_ned(
    p0_ned: Tuple[float, float],
    p1_ned: Tuple[float, float],
    nfz_cells: Iterable[Cell],
    margin: float = 0.02,
) -> bool:
    """Return True if the 2D NED segment p0->p1 intersects any NFZ cell (expanded by margin)."""
    for cell in nfz_cells:
        cn, ce, _ = cell_to_ned(cell)
        nmin = cn - HALF_CELL_M - margin
        nmax = cn + HALF_CELL_M + margin
        emin = ce - HALF_CELL_M - margin
        emax = ce + HALF_CELL_M + margin
        if _segment_intersects_aabb_2d(p0_ned, p1_ned, nmin, nmax, emin, emax):
            return True
    return False
