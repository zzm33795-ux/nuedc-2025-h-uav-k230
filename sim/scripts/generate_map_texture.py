#!/usr/bin/env python3
"""Generate the NUEDC H patrol mat and the matching ENU scenario manifest."""

import argparse
import json
from pathlib import Path
import re

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont


SIM = Path(__file__).resolve().parents[1]
ART = SIM / "scripts/map_art"
TEXTURE = Path("models/nuedc_2025_h_map/materials/textures/map_2025_h.png")
SCENARIO = Path("config/default_scenario.json")
PIXELS_PER_METER = 400
SIZE = (2000, 1600)
COLUMNS, ROWS = 9, 7
CELL_SIZE = 0.5
TAKEOFF_CELL = (8, 0)
DEFAULT_NFZ = ("A3B3", "A4B3", "A5B3")
# Figure 1 artwork and approximate placement. Offsets are east, north in meters.
ANIMALS = (
    ("elephant", 1, "A3B7", 0.00, -0.05),
    ("elephant", 2, "A5B7", -0.04, -0.05),
    ("tiger", 1, "A1B3", 0.00, -0.04),
    ("tiger", 2, "A7B3", -0.09, -0.10),
    ("wolf", 1, "A8B2", 0.10, 0.05),
    ("wolf", 2, "A8B2", -0.09, -0.02),
    ("monkey", 1, "A3B5", -0.03, 0.07),
    ("monkey", 2, "A3B5", 0.06, -0.12),
    ("peacock", 1, "A1B2", 0.04, 0.05),
    ("peacock", 2, "A9B4", 0.03, 0.13),
)


def cell_from_code(code):
    if not re.fullmatch(r"A[1-9]B[1-7]", code):
        raise ValueError(f"{code!r} must be a cell code in A1..A9 and B1..B7")
    return int(code[1]) - 1, int(code[3]) - 1


def cell_code(cell):
    column, row = cell
    return f"A{column + 1}B{row + 1}"


def cell_center(cell):
    column, row = cell
    return (column - 8) * CELL_SIZE, row * CELL_SIZE


def pixel(x, y):
    return (x + 4.50) * PIXELS_PER_METER, (3.50 - y) * PIXELS_PER_METER


def parse_nfz(codes):
    cells = sorted(set(map(cell_from_code, codes)))
    if len(cells) != 3:
        raise ValueError("--nfz requires three distinct cells")
    if TAKEOFF_CELL in cells:
        raise ValueError("--nfz cannot cover the takeoff cell A9B1")
    west, south = cells[0]
    row = [(west + i, south) for i in range(3)]
    column = [(west, south + i) for i in range(3)]
    if cells != row and cells != column:
        raise ValueError("--nfz cells must form a straight, contiguous row or column")
    return cells


def draw_grid(image):
    left, top, right, bottom = 100, 100, 1900, 1500
    mask = np.zeros((SIZE[1], SIZE[0]), dtype=bool)
    # One 400 px/m pixel with 20% coverage represents the 0.05 cm print line.
    for x in range(left, right + 1, 200):
        for y in range(top, bottom, 44):
            mask[y:min(y + 28, bottom), x] = True
    for y in range(top, bottom + 1, 200):
        for x in range(left, right, 44):
            mask[y, x:min(x + 28, right)] = True
    image[mask] = (0.8 * image[mask] + 0.2 * 48).round().astype(np.uint8)


def draw_reference_marks(image):
    # Rasterize the measured widths and circle on a fractional-pixel grid.
    scale = 5
    mask = Image.new("L", (SIZE[0] * scale, SIZE[1] * scale))
    pen = ImageDraw.Draw(mask)
    west, north = (round(v * scale) for v in pixel(-4.25, 3.25))
    east, south = (round(v * scale) for v in pixel(0.25, -0.25))
    width = round(0.018 * PIXELS_PER_METER * scale)
    pen.line((west, north, east, north), fill=255, width=width)
    pen.line((east, north, east, south), fill=255, width=width)
    image.paste((0, 0, 0), mask=mask.resize(SIZE, Image.Resampling.BOX))

    pen.rectangle((0, 0, mask.width, mask.height), fill=0)
    x, y = (round(v * scale) for v in pixel(*cell_center(TAKEOFF_CELL)))
    radius = round(0.21 * PIXELS_PER_METER * scale)
    pen.ellipse((x - radius, y - radius, x + radius - 1, y + radius - 1), fill=255)
    image.paste((231, 24, 31), mask=mask.resize(SIZE, Image.Resampling.BOX))


def draw_labels(image):
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", size=40)
    except OSError:
        font = ImageFont.load_default(size=40)
    label_style = {
        "font": font,
        "anchor": "mm",
        "fill": (27, 26, 22),
        "stroke_width": 2,
        "stroke_fill": (244, 236, 213),
    }
    pen = ImageDraw.Draw(image)
    for column in range(COLUMNS):
        x, _ = cell_center((column, 0))
        pen.text(pixel(x, -0.375), f"A{column + 1}", **label_style)
    for row in range(ROWS):
        _, y = cell_center((0, row))
        pen.text(pixel(-4.375, y), f"B{row + 1}", **label_style)


def opaque_center(sticker):
    # Keep the aiming point near the artwork center with a fully opaque margin.
    opaque = sticker.getchannel("A").point(lambda alpha: 255 if alpha == 255 else 0)
    interior = np.asarray(opaque.filter(ImageFilter.MinFilter(5)))
    rows, columns = np.nonzero(interior[2:-2, 2:-2])
    rows, columns = rows + 2, columns + 2
    distance = (columns + 0.5 - sticker.width / 2) ** 2 + (rows + 0.5 - sticker.height / 2) ** 2
    nearest = distance.argmin()
    return columns[nearest] + 0.5, rows[nearest] + 0.5


def place_animals(image, nfz):
    home_cells = dict.fromkeys(cell_from_code(animal[2]) for animal in ANIMALS)
    available = {
        (column, row) for column in range(COLUMNS) for row in range(ROWS)
    } - set(nfz) - {TAKEOFF_CELL} - home_cells.keys()
    for cell in home_cells:
        home_cells[cell] = cell
        if cell in nfz:
            # Keep animals from the same cell together when the NFZ moves.
            column, row = cell
            nearest = min(
                available,
                key=lambda candidate: (
                    abs(candidate[0] - column) + abs(candidate[1] - row), candidate
                ),
            )
            home_cells[cell] = nearest
            available.remove(nearest)

    placements = []
    for species, variant, home, dx, dy in ANIMALS:
        cell = home_cells[cell_from_code(home)]
        x, y = cell_center(cell)
        x, y = round(x + dx, 3), round(y + dy, 3)
        length = 0.30 if species == "elephant" else 0.15
        with Image.open(ART / f"{species}_{variant}.png") as source:
            target_length = round(PIXELS_PER_METER * length)
            ratio = target_length / max(source.size)
            size = tuple(round(edge * ratio) for edge in source.size)
            sticker = source.resize(size, Image.Resampling.LANCZOS)
        u, v = pixel(x, y)
        left, top = round(u - sticker.width / 2), round(v - sticker.height / 2)
        outline = Image.new("L", (sticker.width + 4, sticker.height + 4))
        outline.paste(sticker.getchannel("A"), (2, 2))
        # A thin warm keyline keeps each cutout legible over the printed terrain.
        outline = outline.filter(ImageFilter.MaxFilter(5)).point(lambda p: p * 0.75)
        image.paste((246, 235, 204), (left - 2, top - 2, left + sticker.width + 2,
                                     top + sticker.height + 2), outline)
        image.paste(sticker, (left, top), sticker)
        center_u, center_v = opaque_center(sticker)
        placements.append({
            "species": species,
            "variant": variant,
            "cell": cell_code(cell),
            "center_enu_m": [
                round((left + center_u) / PIXELS_PER_METER - 4.50, 5),
                round(3.50 - (top + center_v) / PIXELS_PER_METER, 5),
                0.0,
            ],
            "length_m": length,
        })
    return placements


def generate(nfz):
    with Image.open(ART / "figure_1_terrain.jpg") as terrain:
        image = np.array(terrain.resize(SIZE, Image.Resampling.LANCZOS))
    draw_grid(image)
    west, north = cell_center((nfz[0][0], max(row for _, row in nfz)))
    east, south = cell_center((nfz[-1][0], min(row for _, row in nfz)))
    left, top = (round(v) for v in pixel(west - 0.25, north + 0.25))
    right, bottom = (round(v) for v in pixel(east + 0.25, south - 0.25))
    image[top:bottom, left:right] = (180, 180, 180)
    image = Image.fromarray(image)
    draw_reference_marks(image)
    draw_labels(image)
    animals = place_animals(image, nfz)

    metadata = {
        "world": "nuedc_2025_h",
        "coordinate_frame": "ENU",
        "takeoff_cell": "A9B1",
        "takeoff_enu_m": [0.0, 0.0, 0.0],
        "takeoff_diameter_m": 0.42,
        "grid": {
            "columns": COLUMNS,
            "rows": ROWS,
            "cell_size_m": CELL_SIZE,
            "a1b1_center_enu_m": [-4.0, 0.0, 0.0],
            "bounds_enu_m": {"x": [-4.25, 0.25], "y": [-0.25, 3.25]},
        },
        "mat": {
            "center_enu_m": [-2.0, 1.5, 0.0],
            "size_m": [5.0, 4.0, 0.004],
            "bounds_enu_m": {"x": [-4.5, 0.5], "y": [-0.5, 3.5]},
            "texture": TEXTURE.as_posix(),
            "texture_size_px": list(SIZE),
        },
        "nfz_cells": [cell_code(cell) for cell in nfz],
        "nfz_bounds_enu_m": {"x": [west - 0.25, east + 0.25], "y": [south - 0.25, north + 0.25]},
        "nfz_rgb": [180, 180, 180],
        "animals": animals,
        "artwork_source": "2025 NUEDC Problem H, Figure 1",
    }
    for output in (TEXTURE, SCENARIO):
        (SIM / output).parent.mkdir(parents=True, exist_ok=True)
    image.save(SIM / TEXTURE, optimize=True)
    (SIM / SCENARIO).write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--nfz", nargs=3, metavar=("CELL1", "CELL2", "CELL3"), type=str.upper,
        default=DEFAULT_NFZ, help="three consecutive horizontal or vertical cells",
    )
    args = parser.parse_args()
    try:
        nfz = parse_nfz(args.nfz)
    except ValueError as error:
        parser.error(str(error))
    generate(nfz)
    print(f"Generated {TEXTURE} and {SCENARIO} for {', '.join(map(cell_code, nfz))}")


if __name__ == "__main__":
    main()
