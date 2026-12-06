#!/usr/bin/env python3
"""Generate the UAV's tiled surface maps and dimensioned equipment artwork."""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


OUTPUT = (
    Path(__file__).resolve().parents[1]
    / "models/uav_5inch_k230/materials/textures"
)
RNG = np.random.default_rng(230743)


def save_rgb(name, values):
    Image.fromarray(np.uint8(np.clip(values, 0, 255))).save(OUTPUT / f"{name}.png")


def normal_map(name, height, strength):
    # PNG rows run downward, opposite the mesh's texture V axis.
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) / 2
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) / 2
    normal = np.stack((-strength * dx, strength * dy, np.ones_like(height)), axis=-1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    save_rgb(name, (normal + 1) * 127.5)


def carbon():
    size = 1024
    # A 16 mm tile contains 8 tows per axis. Adjacent rows shift by one crossing.
    y, x = np.indices((size, size), dtype=np.float32) * (8 / size)
    warp_over = (np.floor(x) - np.floor(y)) % 4 < 2
    across = np.where(warp_over, x, y)
    along = np.where(warp_over, y, x)
    bundle = np.sin(np.pi * (across % 1)) ** 0.46
    bridge = 0.9 + 0.1 * np.sin(np.pi * ((along + np.floor(across)) % 2) / 2)
    fibers = np.cos(2 * np.pi * (22 * across + 0.05 * np.sin(2 * np.pi * along)))
    height = bundle * bridge + 0.024 * fibers
    shade = bundle * (0.61 + 0.36 * warp_over) * bridge + 0.044 * fibers
    shade += RNG.normal(0, 0.018, shade.shape)
    dark = np.array([23, 25, 29])
    light = np.array([38, 42, 49])
    save_rgb("carbon_3k_albedo", dark + shade[..., None] * (light - dark))
    normal_map("carbon_3k_normal", height, 3.7)
    roughness = (0.37 + 0.075 * (1 - bundle) + 0.017 * (1 - warp_over) + 0.007 * fibers)
    Image.fromarray(np.uint8(roughness * 255)).save(OUTPUT / "carbon_3k_roughness.png")


def surface_maps():
    size = 512
    y, x = np.indices((size, size), dtype=np.float32) / size
    noise = RNG.normal(0, 1, (size, size))
    pla_layers = np.cos(2 * np.pi * 32 * y)
    pla_layers += 0.26 * np.cos(2 * np.pi * (38 * x + 3 * y))
    normal_map("pla_layers_normal", pla_layers + 0.09 * noise, 0.65)
    save_rgb(
        "pla_charcoal",
        np.array([42, 47, 53]) + (0.9 * noise + 1.45 * pla_layers)[..., None],
    )
    molded = np.sin(2 * np.pi * (6 * x + 12 * y + 0.15 * np.sin(2 * np.pi * x)))
    save_rgb(
        "prop_smoke_albedo",
        np.array([36, 40, 46]) + (0.56 * noise + 0.79 * molded)[..., None],
    )
    brushed = (
        0.62 * np.sin(2 * np.pi * 104 * y)
        + 0.21 * np.cos(2 * np.pi * (143 * y + 2 * x))
        + 0.15 * noise
    )
    normal_map("machined_normal", brushed, 0.19)
    ripples = np.sin(2 * np.pi * 36 * y) * np.sin(2 * np.pi * 36 * x)
    normal_map("woven_strap_normal", ripples + 0.09 * noise, 0.55)


def grain_image(size, color, strength=1.3):
    w, h = size
    grain = RNG.normal(0, strength, (h, w, 1))
    return Image.fromarray(np.uint8(np.clip(np.array(color) + grain, 0, 255)))


def font(size, bold=False):
    family = "DejaVuSansMono-Bold.ttf" if bold else "DejaVuSansMono.ttf"
    return ImageFont.truetype(family, size)


def battery():
    # The 1024 px atlas maps once around the long axis. The top and two sides
    # have independent reading directions. Wrinkles run parallel to the folds.
    w, h = 1536, 1024
    y, x = np.indices((h, w), dtype=np.float32)
    envelope = np.maximum(1 - x / 190, 1 - (w - 1 - x) / 190).clip(0, 1)
    fold = 1.9 * envelope * np.sin(0.045 * y + 0.008 * x)
    grain = RNG.normal(0, 0.9, (h, w))
    film = np.array([30, 33, 37]) + (fold + grain)[..., None]
    image = Image.fromarray(np.uint8(film))
    draw = ImageDraw.Draw(image)
    gray, white, cyan, yellow = "#9ba8ab", "#e4e9e7", "#73bfc0", "#dcae58"

    def label(top, vertical_flip=False):
        layer = Image.new("RGBA", (w, 246))
        art = ImageDraw.Draw(layer)
        art.rounded_rectangle((405, 24, 1166, 219), 10, fill="#20272b", outline="#48565a", width=3)
        art.polygon([(406, 24), (451, 24), (425, 219), (406, 219)], fill=cyan)
        art.line((464, 69, 1120, 69), fill="#566267", width=2)
        art.text((463, 34), "FLIGHT PACK    /    4S 14.8V", font=font(27, True), fill=cyan)
        art.text((461, 78), "2200mAh", font=font(71, True), fill=white)
        art.text((824, 100), "35C LiPo", font=font(42, True), fill=white)
        art.text((465, 167), "LITHIUM POLYMER   /   BALANCE CHARGE", font=font(23), fill=gray)
        art.polygon([(1070, 174), (1084, 198), (1056, 198)], outline=yellow, width=3)
        art.line((1070, 181, 1070, 188), fill=yellow, width=2)
        art.point((1070, 193), fill=yellow)
        art.rectangle((1102, 178, 1128, 198), outline=gray, width=2)
        art.line((1128, 184, 1133, 184, 1133, 192, 1128, 192), fill=gray, width=2)
        if vertical_flip:
            layer = layer.transpose(Image.Transpose.ROTATE_180)
        image.paste(layer, (0, top), layer)

    label(24)
    label(280)
    label(535, vertical_flip=True)
    draw.line((83, 0, 83, h), fill="#22272b", width=4)
    draw.line((w - 85, 0, w - 85, h), fill="#181c20", width=4)
    draw.text((590, 899), "4S  •  32.56 Wh  •  35C", font=font(32), fill=gray)
    image.save(OUTPUT / "battery_4s_label.png")


class BoardArt:
    """Draw board artwork in the same millimeter coordinates as the meshes."""

    pixels_per_mm = 24

    def __init__(self, width, height, color=(20, 23, 28)):
        self.width = width
        self.height = height
        scale = self.pixels_per_mm
        self.image = grain_image((round(width * scale), round(height * scale)), color, 0.55)
        self.draw = ImageDraw.Draw(self.image)

    def point(self, x, y):
        scale = self.pixels_per_mm
        return round((self.width / 2 + x) * scale), round((self.height / 2 - y) * scale)

    def rect(self, x, y, width, height, color, outline=None):
        self.draw.rectangle((*self.point(x - width / 2, y + height / 2),
                             *self.point(x + width / 2, y - height / 2)),
                            fill=color, outline=outline, width=2)

    def circle(self, x, y, radius, color):
        self.draw.ellipse((*self.point(x - radius, y + radius),
                           *self.point(x + radius, y - radius)), fill=color)

    def text(self, x, y, value, height=0.9, color="#e5e4dd", bold=False, chinese=False):
        size = round(height * self.pixels_per_mm)
        if chinese:
            face = ImageFont.truetype("NotoSansCJK-Bold.ttc", size, index=2)
        else:
            face = font(size, bold)
        self.draw.text(self.point(x, y), value, fill=color, font=face, anchor="mm")

    def line(self, points, color, width=2):
        self.draw.line([self.point(x, y) for x, y in points], fill=color, width=width)

    def holes(self, locations, radius):
        for x, y in locations:
            self.circle(x, y, radius + 0.90, "#605342")
            self.circle(x, y, radius + 0.74, "#b28c49")
            for angle in np.linspace(0, 2 * np.pi, 8, endpoint=False):
                self.circle(x + (radius + 0.42) * np.cos(angle),
                            y + (radius + 0.42) * np.sin(angle), 0.12, "#e1be78")
            self.circle(x, y, radius, "#0e1014")

    def passives(self, regions):
        for x, y, columns, rows in regions:
            for i in range(columns):
                for j in range(rows):
                    px = x + i * 1.42 + j % 2 * 0.29
                    py = y + j * 1.46
                    height = 0.72 if (i + j) % 3 else 0.95
                    self.rect(px, py, 1.05, height, "#b5ad94")
                    self.rect(px, py, 0.59, height, ("#706048", "#282a30")[(i + j) % 2])

    def logo(self, x, y):
        self.circle(x - 1.8, y, 1.15, "#184c8a")
        self.line([(x - 2.4, y - 0.45), (x - 2.4, y + 0.4),
                   (x - 1.35, y + 0.4), (x - 1.35, y - 0.45),
                   (x - 1.86, y - 0.45), (x - 1.86, y + 0.03)], "#f5f6f8", 4)
        self.text(x + 1.5, y, "LCSC", 1.15, bold=True)

    def save(self, name):
        self.image.save(OUTPUT / f"{name}.png")


def pcb_art():
    k230 = BoardArt(70, 45, (20, 23, 28))
    back = BoardArt(70, 45, (19, 22, 26))
    corners = [(x, y) for x in (-29.5, 29.5) for y in (-18, 18)]
    for side in (k230, back):
        side.holes(corners, 1.25)
        for i in range(20):
            x = (i - 9.5) * 2.54
            for y in (16.13, 18.67):
                side.rect(x, y, 1.40, 1.36, "#aa8c51")
                side.circle(x, y, 0.36, "#504032")
            for offset in (0, 0.40):
                end = 10.4 - (i % 3) * 0.6 - offset
                side.line([(x + offset, 15.2), (x + offset, 14.0),
                           (x + 0.76 + offset, 13.2), (x + 0.76 + offset, end)],
                          "#33353a", 2)
                side.circle(x + .76 + offset, end, .11, "#807053")
    k230.passives([(-28, -14.9, 9, 3), (-27.4, -1.9, 7, 3), (-26.4, 6.1, 7, 4),
                   (-16, -10.8, 5, 4), (13, -8.5, 7, 4), (18, -0.8, 9, 2),
                   (18, 10.4, 7, 2), (-10, -18.0, 12, 2), (27.1, -8.0, 4, 2)])
    k230.text(-7.7, 13.0, "立创·庐山派-K230", 2.15, bold=True, chinese=True)
    k230.text(-8.0, -9.25, "CanMV", 2.55, bold=True)
    k230.logo(25.1, 12.25)
    for x, y, label in (
        (-24.5, 20.5, "1"), (24.4, 20.5, "39"), (-27.6, 8.5, "BOOT"),
        (-27.6, -9.5, "RST"), (-29.6, 13.0, "RGB"), (-28.2, -1.2, "UART2"),
        (27.8, -12.8, "AUDIO"), (29.4, 6.6, "2.4G"), (29.2, -7.05, "BEEP"),
        (-22.0, -16.1, "USB"), (-14.4, -17.3, "8–24V"), (-7.3, -17.3, "IO3"),
        (1, -17.3, "IO2"), (8.0, -15.0, "CSI2"), (17.0, -12, "HOST"),
    ):
        k230.text(x, y, label, 0.93, bold=True)
    back.passives([(-22, 9, 14, 3), (-18, -11, 12, 6), (0, -5, 12, 4), (-29, 0, 5, 4)])
    back.logo(-12, 5)
    back.text(-12, 1.8, "立创开源硬件", 1.55, bold=True, chinese=True)
    back.text(-11, -3, "LUSHAN PI   CANMV", 1.28, bold=True)
    for x, label in ((-16, "MIPI DSI"), (0, "CSI1"), (16, "CSI0")):
        back.text(x, 14, label, 1.05)
    back.text(24, -10.25, "TF CARD", 1.15, bold=True)
    for index in range(24):
        x = (index - 11.5) * 1.27
        back.rect(x, -20.7, 0.78, 1.6, "#b29354")
    atlas = Image.new("RGB", (k230.image.width, k230.image.height * 2))
    atlas.paste(k230.image, (0, 0))
    atlas.paste(back.image, (0, k230.image.height))
    atlas.save(OUTPUT / "pcb_k230_top.png")

    aio = BoardArt(36, 36, (19, 20, 23))
    aio.holes([(x, y) for x in (-12.75, 12.75) for y in (-12.75, 12.75)], 1.5)
    aio.passives([(-13, -10, 5, 7), (-8.5, 7.0, 11, 3), (6, -9.8, 6, 5),
                  (-8, -15, 10, 2), (14, 0, 2, 6), (-5.6, -7.2, 7, 2)])
    aio.text(-4.8, 10.9, "MicoAir743v2", 1.42, bold=True)
    aio.text(0.6, -10.2, "AIO 35A", 1.65, bold=True)
    for x, y, label in ((-15, 6, "USB"), (7, 7.8, "TF"), (14, 2.1, "UART"),
                        (-8.2, 5.2, "BOOT"), (7, -13.8, "BAT"), (-15.1, -4, "2"),
                        (14.7, 9, "1"), (-8.0, 15.9, "3"), (12, -15.8, "4")):
        aio.text(x, y, label, 1.0)
    aio.line([(10.6, 13.9), (12.8, 16), (14.9, 13.9)], "#e9e8e2", 8)
    aio.save("pcb_h743_top")

    gc2093 = BoardArt(25, 24, (20, 23, 26))
    gc2093.holes([(x, y) for x in (-10, 10) for y in (-9.5, 9.5)], 1.0)
    gc2093.passives([(-6.5, 8.4, 8, 2), (-6.5, -10.2, 8, 2), (8.7, -5.5, 2, 7)])
    gc2093.text(0, 10.6, "GC2093  •  2MP", 1.29, bold=True)
    gc2093.text(0, -10.5, "22P MIPI CSI", 1.05)
    gc2093.save("pcb_gc2093_top")

    mtf = BoardArt(21.6, 16, (18, 20, 24))
    mtf.holes([(-8.6, -5.9), (8.6, -5.9)], 1.0)
    mtf.passives([(-8.2, -1.1, 6, 2), (-8.4, 4.9, 4, 1), (4, -3.1, 4, 2),
                  (4.7, 3.9, 4, 2), (-1.2, -3.3, 2, 4)])
    mtf.text(0.0, 5.9, "MicoAir", 1.05, bold=True)
    mtf.text(0.0, -6.5, "MTF-02P", 1.40, "#e1d2ad", bold=True)
    mtf.save("pcb_mtf02p_top")

    ribbon = Image.new("RGB", (768, 160), "#e3dfd3")
    draw = ImageDraw.Draw(ribbon)
    for i in range(22):
        y = 11 + i * 6.55
        draw.line((1, y, 766, y), fill="#cabc9d", width=1)
        for x in (0, 742):
            draw.rectangle((x, y - 1, x + 25, y + 1), fill="#bd9149")
    for left, right in ((24, 54), (713, 744)):
        draw.rectangle((left, 1, right, 158), fill="#236398")
    ribbon.save(OUTPUT / "gc2093_csi2_fpc.png")


def hardware_decals():
    for name, words, subline, dark in (
        ("e22_shield", "EBYTE", "E22-400T22S   433 MHz", False),
        ("ubec_shield", "UBEC", "5V / 3A", False),
        ("stm32h743_package", "STM32H743", "ARM  /  M7", True),
        ("capacitor_sleeve", "470 µF", "25 V    − − −", True),
    ):
        image = grain_image((512, 256), (27, 30, 32) if dark else (132, 139, 141), 2)
        draw = ImageDraw.Draw(image)
        color = "#bfc4bb" if dark else "#272e31"
        draw.text((256, 92), words, font=font(55, True), fill=color, anchor="mm")
        draw.text((256, 163), subline, font=font(34), fill=color, anchor="mm")
        image.save(OUTPUT / f"{name}.png")
    receiver = BoardArt(47, 26.2, (20, 21, 23))
    receiver.rect(-2.5, 0, 36, 19.5, "#292b2d", "#585959")
    receiver.rect(-2.5, 7.7, 36, 4.1, "#956033")
    receiver.text(-2.5, 7.7, "FLYSKY  •  2.4 GHz", 1.95, bold=True)
    receiver.text(-2.5, 2.2, "FS-iA6B", 3.65, bold=True)
    receiver.text(-2.5, -2.6, "AFHDS 2A", 1.81)
    receiver.text(-2.5, -6.3, "6 CHANNEL RECEIVER", 1.65)
    receiver.save("fs_ia6b_label")


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    carbon()
    surface_maps()
    battery()
    pcb_art()
    hardware_decals()


if __name__ == "__main__":
    main()
