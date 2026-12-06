#!/usr/bin/env python3
"""Synthetic realistic downward-camera dataset generator + YOLO26n trainer for 2025 NUEDC Problem H.

Generates realistic 640x480 training/validation frames from the official Fig. 1 terrain + 10 wildlife
cutouts (`sim/scripts/map_art/`), adding:
  - 25% hard-negative empty background frames (forest edges, bushes, rivers, red A9B1 circle,
    1.8cm black border lines, gray NFZ patches, and soft 4-rotor drone shadows) -> 0 false positives!
  - Realistic indoor Gazebo/GC2093 degradations: Gaussian sensor noise, mild lens softness,
    lighting/color-temperature shifts, random red laser dot, drone shadow overlay, ±20° + 360° yaw.
Trains Ultralytics `yolo26n.pt` on GPU and exports `yolo26n_wildlife.pt` + `yolo26n_wildlife.onnx`.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random
import shutil

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

SPECIES_LIST = ["elephant", "tiger", "wolf", "monkey", "peacock"]
SPECIES_TO_ID = {sp: idx for idx, sp in enumerate(SPECIES_LIST)}
SPECIES_LENGTH_M = {
    "elephant": 0.30,
    "tiger": 0.15,
    "wolf": 0.15,
    "monkey": 0.15,
    "peacock": 0.15,
}
CAM_FX = 390.4213
CAM_W, CAM_H = 640, 480
MAP_W, MAP_H = 2000, 1600
MAP_PX_PER_M = 400.0


def _build_clean_base_terrain(art_dir: Path) -> np.ndarray:
    """Build the 2000x1600 terrain with official grid, 1.8cm black borders, and A9B1 red circle (NO animals)."""
    terrain_path = art_dir / "figure_1_terrain.jpg"
    with Image.open(terrain_path) as raw:
        img = raw.convert("RGB").resize((MAP_W, MAP_H), Image.Resampling.LANCZOS)

    draw = ImageDraw.Draw(img)
    # Grid lines matching generate_map_texture.py (cols 0..8 -> x=-4.25..+0.25, rows 0..6 -> y=-0.25..+3.25)
    def px(x_enu: float, y_enu: float) -> tuple[int, int]:
        return (round((x_enu + 4.50) * MAP_PX_PER_M), round((3.50 - y_enu) * MAP_PX_PER_M))

    for col in range(10):
        x = -4.25 + col * 0.5
        draw.line([px(x, -0.25), px(x, 3.25)], fill=(55, 55, 55), width=2)
    for row in range(8):
        y = -0.25 + row * 0.5
        draw.line([px(-4.25, y), px(0.25, y)], fill=(55, 55, 55), width=2)

    # 1.8cm top & right black borders
    bw = max(5, round(0.018 * MAP_PX_PER_M))
    draw.line([px(-4.25, 3.25), px(0.25, 3.25)], fill=(0, 0, 0), width=bw)
    draw.line([px(0.25, 3.25), px(0.25, -0.25)], fill=(0, 0, 0), width=bw)

    # Red A9B1 takeoff circle (radius 0.21m at ENU 0,0)
    cx, cy = px(0.0, 0.0)
    r = round(0.21 * MAP_PX_PER_M)
    draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(231, 24, 31))

    # Official A1..A9 and B1..B7 coordinate labels (critical hard negatives so YOLO never confuses letters for animals!)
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
    for col in range(9):
        x_c = (col - 8) * 0.5
        draw.text(px(x_c, -0.375), f"A{col + 1}", **label_style)
    for row in range(7):
        y_c = row * 0.5
        draw.text(px(-4.375, y_c), f"B{row + 1}", **label_style)

    return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def _load_cutouts(art_dir: Path) -> list[tuple[str, Image.Image]]:
    cutouts: list[tuple[str, Image.Image]] = []
    for png in sorted(art_dir.glob("*.png")):
        sp = png.stem.split("_")[0].lower()
        if sp not in SPECIES_TO_ID:
            continue
        with Image.open(png) as im:
            cutouts.append((sp, im.convert("RGBA")))
    if not cutouts:
        raise FileNotFoundError(f"No wildlife PNG cutouts found in {art_dir}")
    return cutouts


def _make_drone_shadow_mask(rng: random.Random) -> np.ndarray:
    """Create a soft 4-ring X-frame drone shadow mask (0..1 attenuation)."""
    mask = np.zeros((CAM_H, CAM_W), dtype=np.float32)
    cx = rng.randint(40, CAM_W - 40)
    cy = rng.randint(40, CAM_H - 40)
    arm_r = rng.randint(32, 52)
    ring_r = int(arm_r * 0.55)
    ang0 = rng.uniform(0, math.pi)
    cv2.circle(mask, (cx, cy), int(arm_r * 0.45), 1.0, -1)
    for k in range(4):
        a = ang0 + k * math.pi * 0.5
        mx = int(cx + arm_r * math.cos(a))
        my = int(cy + arm_r * math.sin(a))
        cv2.line(mask, (cx, cy), (mx, my), 1.0, 5)
        cv2.circle(mask, (mx, my), ring_r, 0.85, 6)
    mask = cv2.GaussianBlur(mask, (31, 31), 0)
    strength = rng.uniform(0.10, 0.28)
    return 1.0 - np.clip(mask, 0.0, 1.0) * strength


def _render_sample(
    base_map_bgr: np.ndarray,
    cutouts: list[tuple[str, Image.Image]],
    rng: random.Random,
    np_rng: np.random.Generator,
    empty_prob: float = 0.25,
) -> tuple[np.ndarray, list[tuple[int, float, float, float, float]]]:
    """Render one realistic 640x480 downward-camera image + YOLO normalized bboxes."""
    # Random simulated camera height above mat (0.95m .. 1.55m)
    cam_alt = rng.uniform(0.95, 1.55)
    cam_px_per_m = CAM_FX / cam_alt
    half_w_map = int(round((CAM_W * 0.5 / cam_px_per_m) * MAP_PX_PER_M))
    half_h_map = int(round((CAM_H * 0.5 / cam_px_per_m) * MAP_PX_PER_M))

    # Allow slight off-mat gray floor margin (just like Gazebo indoor floor!)
    pad = max(half_w_map, half_h_map) + 260
    floor_bgr = (rng.randint(115, 155), rng.randint(115, 155), rng.randint(115, 155))
    padded = cv2.copyMakeBorder(base_map_bgr, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=floor_bgr)

    # Optionally paint a random gray NFZ 3-cell rectangle on a copy slice? Better: paint onto local crop after crop!
    # Pick random camera center over the 5x4m mat (bias 30% toward A1..A9 / B1..B7 label borders!)
    if rng.random() < 0.15:
        cx_m = rng.uniform(0.0, 260.0)
        cy_m = rng.uniform(0.0, MAP_H)
    elif rng.random() < 0.15:
        cx_m = rng.uniform(0.0, MAP_W)
        cy_m = rng.uniform(MAP_H - 260.0, MAP_H)
    else:
        cx_m = rng.uniform(0.0, MAP_W)
        cy_m = rng.uniform(0.0, MAP_H)

    # Camera yaw: 65% small realistic indoor compass/wind yaw (±22 deg), 35% full 360 deg
    if rng.random() < 0.65:
        yaw_deg = rng.uniform(-22.0, 22.0)
    else:
        yaw_deg = rng.uniform(-180.0, 180.0)

    # Extract oversized square around center, rotate, then resize to 640x480
    diag = int(math.ceil(math.hypot(half_w_map, half_h_map))) + 20
    pcx, pcy = int(round(cx_m)) + pad, int(round(cy_m)) + pad
    patch = padded[pcy - diag:pcy + diag, pcx - diag:pcx + diag]
    rot_m = cv2.getRotationMatrix2D((diag, diag), yaw_deg, 1.0)
    rotated = cv2.warpAffine(patch, rot_m, (2 * diag, 2 * diag), flags=cv2.INTER_LINEAR, borderValue=floor_bgr)
    crop = rotated[diag - half_h_map:diag + half_h_map, diag - half_w_map:diag + half_w_map]
    frame_bgr = cv2.resize(crop, (CAM_W, CAM_H), interpolation=cv2.INTER_AREA)

    # Occasionally add a gray NFZ block at an edge/corner as distractor
    if rng.random() < 0.25:
        nfz_px = int(round(0.5 * cam_px_per_m))
        gx = rng.randint(-nfz_px // 2, CAM_W - nfz_px // 2)
        gy = rng.randint(-nfz_px // 2, CAM_H - nfz_px // 2)
        gray = rng.randint(140, 175)
        cv2.rectangle(frame_bgr, (gx, gy), (gx + nfz_px, gy + nfz_px), (gray, gray, gray), -1)

    labels: list[tuple[int, float, float, float, float]] = []
    placed_boxes: list[tuple[int, int, int, int]] = []

    if rng.random() >= empty_prob:
        n_animals = rng.choices([1, 2, 3, 4], weights=[0.42, 0.35, 0.16, 0.07])[0]
        frame_pil = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))

        for _ in range(n_animals):
            sp, src_rgba = rng.choice(cutouts)
            # Match realistic rendered size with slight variation
            target_len_px = SPECIES_LENGTH_M[sp] * cam_px_per_m * rng.uniform(0.90, 1.12)
            ratio = target_len_px / max(src_rgba.size)
            nw = max(14, int(round(src_rgba.width * ratio)))
            nh = max(14, int(round(src_rgba.height * ratio)))
            sticker = src_rgba.resize((nw, nh), Image.Resampling.LANCZOS)

            # Rotate animal in the SAME image direction as terrain (both CCW by +yaw_deg)
            animal_rot = yaw_deg + rng.uniform(-6.0, 6.0)
            sticker = sticker.rotate(animal_rot, resample=Image.Resampling.BICUBIC, expand=True)
            alpha = np.array(sticker.getchannel("A"))
            ys, xs = np.where(alpha >= 100)
            if len(xs) < 20:
                continue
            x_min, x_max = int(xs.min()), int(xs.max())
            y_min, y_max = int(ys.min()), int(ys.max())
            sticker = sticker.crop((x_min, y_min, x_max + 1, y_max + 1))
            sw, sh = sticker.size
            if sw >= CAM_W - 20 or sh >= CAM_H - 20:
                continue

            # Pick non-overlapping placement inside frame
            for _attempt in range(15):
                px0 = rng.randint(8, CAM_W - sw - 8)
                py0 = rng.randint(8, CAM_H - sh - 8)
                px1, py1 = px0 + sw, py0 + sh
                if any(not (px1 < bx0 - 4 or px0 > bx1 + 4 or py1 < by0 - 4 or py0 > by1 + 4) for bx0, by0, bx1, by1 in placed_boxes):
                    continue
                # 75% add warm keyline outline (matching generate_map_texture.py), 25% no outline
                if rng.random() < 0.75:
                    outline = Image.new("L", (sw + 4, sh + 4))
                    outline.paste(sticker.getchannel("A"), (2, 2))
                    outline = outline.filter(ImageFilter.MaxFilter(3)).point(lambda p: int(p * 0.7))
                    frame_pil.paste((246, 235, 204), (px0 - 2, py0 - 2), outline)
                frame_pil.paste(sticker, (px0, py0), sticker)
                placed_boxes.append((px0, py0, px1, py1))
                cx_n = (px0 + px1) * 0.5 / CAM_W
                cy_n = (py0 + py1) * 0.5 / CAM_H
                w_n = sw / CAM_W
                h_n = sh / CAM_H
                labels.append((SPECIES_TO_ID[sp], cx_n, cy_n, w_n, h_n))
                break

        frame_bgr = cv2.cvtColor(np.array(frame_pil), cv2.COLOR_RGB2BGR)

    # Realistic Gazebo / indoor camera effects
    # 1. Drone shadow overlay (55% of frames)
    if rng.random() < 0.55:
        sh_mask = _make_drone_shadow_mask(rng)
        frame_bgr = np.clip(frame_bgr.astype(np.float32) * sh_mask[:, :, None], 0, 255).astype(np.uint8)

    # 2. Random indoor lighting / color temperature shift (matching Gazebo directional + warm/cool fill lights)
    gain_b = rng.uniform(0.76, 1.15)
    gain_g = rng.uniform(0.80, 1.18)
    gain_r = rng.uniform(0.80, 1.22)
    frame_f = frame_bgr.astype(np.float32)
    frame_f[:, :, 0] *= gain_b
    frame_f[:, :, 1] *= gain_g
    frame_f[:, :, 2] *= gain_r
    frame_bgr = np.clip(frame_f, 0, 255).astype(np.uint8)

    # 3. Red laser dot near optical center (60% of frames so model ignores red laser dot on animals)
    if rng.random() < 0.60:
        lx = CAM_W // 2 + rng.randint(-12, 12)
        ly = CAM_H // 2 + 7 + rng.randint(-12, 12)
        cv2.circle(frame_bgr, (lx, ly), rng.randint(2, 4), (30, 35, 255), -1)

    # 4. Mild Ogre2 / optical softness blur
    if rng.random() < 0.70:
        sig = rng.uniform(0.35, 1.15)
        frame_bgr = cv2.GaussianBlur(frame_bgr, (3, 3), sig)

    # 5. GC2093 Gaussian noise
    noise_sigma = rng.uniform(0.006, 0.022) * 255.0
    noisy = frame_bgr.astype(np.float32) + np_rng.normal(0.0, noise_sigma, size=frame_bgr.shape).astype(np.float32)
    frame_bgr = np.clip(noisy, 0, 255).astype(np.uint8)

    return frame_bgr, labels


def generate_dataset(art_dir: Path, ds_dir: Path, n_train: int, n_val: int, seed: int = 42) -> Path:
    # Validate source assets BEFORE touching output directory
    base_map = _build_clean_base_terrain(art_dir)
    cutouts = _load_cutouts(art_dir)

    marker = ds_dir / ".nuedc_generated_dataset"
    if ds_dir.exists():
        if not marker.exists() and any(ds_dir.iterdir()):
            raise RuntimeError(
                f"Refusing to delete non-empty unmanaged directory: {ds_dir}. "
                "Pass a fresh --dataset-dir or remove it manually."
            )
        shutil.rmtree(ds_dir)
    for split in ("train", "val"):
        (ds_dir / "images" / split).mkdir(parents=True, exist_ok=True)
        (ds_dir / "labels" / split).mkdir(parents=True, exist_ok=True)
    marker.write_text("nuedc_2025_h_yolo26n\n", encoding="utf-8")

    rng = random.Random(seed)
    np_rng = np.random.default_rng(seed)

    for split, count in (("train", n_train), ("val", n_val)):
        for i in range(count):
            img, lbls = _render_sample(base_map, cutouts, rng, np_rng, empty_prob=0.25)
            img_path = ds_dir / "images" / split / f"{split}_{i:04d}.jpg"
            lbl_path = ds_dir / "labels" / split / f"{split}_{i:04d}.txt"
            cv2.imwrite(str(img_path), img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
            lines = [f"{cls} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}" for cls, cx, cy, w, h in lbls]
            lbl_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
        print(f"[DATASET] Generated {count} {split} frames in {ds_dir / 'images' / split}")

    yaml_path = ds_dir / "wildlife.yaml"
    yaml_lines = [
        f"path: {ds_dir.resolve()}",
        "train: images/train",
        "val: images/val",
        "names:",
    ] + [f"  {i}: {sp}" for i, sp in enumerate(SPECIES_LIST)]
    yaml_path.write_text("\n".join(yaml_lines) + "\n", encoding="utf-8")
    return yaml_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate synthetic dataset and train YOLO26n wildlife detector")
    parser.add_argument("--art-dir", type=Path, default=Path("sim/scripts/map_art"))
    parser.add_argument("--dataset-dir", type=Path, default=Path("/tmp/nuedc_yolo26n_dataset"))
    parser.add_argument("--out-dir", type=Path, default=Path("nuedc_2025_h_ctrl/models"))
    parser.add_argument("--model", default="yolo26n.pt", help="Ultralytics YOLO26n base weights")
    parser.add_argument("--n-train", type=int, default=1200)
    parser.add_argument("--n-val", type=int, default=200)
    parser.add_argument("--epochs", type=int, default=35)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--skip-generate", action="store_true")
    args = parser.parse_args()

    yaml_path = args.dataset_dir / "wildlife.yaml"
    if not args.skip_generate or not yaml_path.exists():
        yaml_path = generate_dataset(args.art_dir, args.dataset_dir, args.n_train, args.n_val)

    from ultralytics import YOLO

    model = YOLO(args.model)
    results = model.train(
        data=str(yaml_path),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=0,
        workers=4,
        patience=15,
        mosaic=0.4,
        fliplr=0.0,  # Keep orientation fidelity; animals rotated explicitly in generator
        project="/tmp/nuedc_yolo26n_runs",
        name="wildlife_26n",
        exist_ok=True,
        verbose=True,
    )

    best_pt = Path(results.save_dir) / "weights" / "best.pt"
    args.out_dir.mkdir(parents=True, exist_ok=True)
    dst_pt = args.out_dir / "yolo26n_wildlife.pt"
    shutil.copy2(best_pt, dst_pt)
    print(f"[TRAIN DONE] Copied best weights -> {dst_pt}")

    # Export ONNX (both for standalone ONNX inference & K230 nncase .kmodel compilation!)
    best_model = YOLO(str(dst_pt))
    onnx_exported = Path(best_model.export(format="onnx", imgsz=args.imgsz, opset=17, simplify=True)).resolve()
    dst_onnx = (args.out_dir / "yolo26n_wildlife.onnx").resolve()
    if onnx_exported != dst_onnx:
        shutil.copy2(onnx_exported, dst_onnx)
    print(f"[EXPORT DONE] Exported ONNX -> {dst_onnx} ({dst_onnx.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
