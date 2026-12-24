#!/usr/bin/env python3
"""Generate the laboratory's textures and room shells.

Outputs, relative to the uav_gazebo package:
  models/lab_materials/textures/*.jpg   procedural textures (fixed random seeds)
  models/room_*/                        one Gazebo model per room in
                                        config/lab_rooms.yaml

The generated files are committed, so this only has to be run after editing
lab_rooms.yaml or a texture below:

  python3 scripts/generate_lab_assets.py             # everything
  python3 scripts/generate_lab_assets.py --rooms     # room shells only

Needs python3-numpy, python3-pil and python3-yaml.

Room walls are meshes rather than SDF boxes because Gazebo stretches a texture
over the whole face of a box; the meshes carry texture coordinates in metres.
Collisions stay plain boxes, which are faster and more robust.
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter
import yaml

PACKAGE = Path(__file__).resolve().parent.parent
MODELS = PACKAGE / 'models'
TEXTURES = MODELS / 'lab_materials' / 'textures'
FLOOR_DEPTH = 0.10
CEILING_DEPTH = 0.10


# --------------------------------------------------------------------------
# Textures
# --------------------------------------------------------------------------
def noise(rng, w, h, cell, amplitude):
    """Smooth, tileable noise with features about `cell` pixels wide."""
    nx, ny = max(2, round(w / cell)), max(2, round(h / cell))
    grid = np.pad(rng.random((ny, nx)).astype(np.float32), 2, mode='wrap')
    big = Image.fromarray(grid).resize(
        (round(w * (nx + 4) / nx), round(h * (ny + 4) / ny)), Image.BICUBIC)
    x0, y0 = round(2 * w / nx), round(2 * h / ny)
    return (np.asarray(big)[y0:y0 + h, x0:x0 + w] - 0.5) * 2 * amplitude


def surface(rng, w, h, colour, layers):
    """A flat colour roughened by several scales of noise."""
    grey = sum(noise(rng, w, h, cell, amp) for cell, amp in layers)
    return np.clip(np.array(colour, np.float32) + grey[..., None], 0, 255)


def to_image(array):
    return Image.fromarray(np.clip(array, 0, 255).astype(np.uint8))


def scuffs(rng, image, count, max_length):
    draw = ImageDraw.Draw(image, 'RGBA')
    w, h = image.size
    for _ in range(count):
        x, y = rng.integers(0, w), rng.integers(0, h)
        dx, dy = rng.integers(-max_length, max_length, 2)
        shade = int(rng.choice([25, 60, 225]))
        draw.line([(x, y), (x + dx, y + dy // 3)],
                  fill=(shade, shade, shade, int(rng.integers(40, 130))),
                  width=int(rng.integers(1, 4)))
    return image


def brick(seed, base, mortar, spread):
    rng = np.random.default_rng(seed)
    w, h = 1600, 1280                                  # 400 px per metre
    out = surface(rng, w, h, mortar, [(4, 12), (60, 8)])
    grain = noise(rng, w, h, 3, 14) + noise(rng, w, h, 25, 12)
    bw, bh, gap = 100, 32, 5                           # 25 cm x 8 cm bricks
    for row in range(h // bh):
        for col in range(w // bw):
            tone = np.array(base) + rng.normal(0, spread) + rng.normal(0, spread / 3, 3)
            x0 = col * bw + (bw // 2 if row % 2 else 0)
            xs = np.arange(x0 + gap, x0 + bw) % w
            ys = np.arange(row * bh + gap, (row + 1) * bh)
            out[np.ix_(ys, xs)] = tone + grain[np.ix_(ys, xs)][..., None]
    return to_image(out)


def concrete(seed, w, h, colour, panel):
    rng = np.random.default_rng(seed)
    image = to_image(surface(rng, w, h, colour, [(300, 16), (70, 14), (12, 9), (2, 9)]))
    draw = ImageDraw.Draw(image, 'RGBA')
    if panel:
        for x in range(0, w, panel):
            draw.line([(x, 0), (x, h)], fill=(50, 50, 50, 190), width=5)
            for y in range(100, h, 270):
                for px in (x + 45, x + panel - 45):
                    draw.ellipse([px - 9, y - 9, px + 9, y + 9], fill=(45, 45, 45, 220))
        draw.line([(0, h // 2), (w, h // 2)], fill=(60, 60, 60, 170), width=4)
    for _ in range(12):                                # cracks
        x, y = rng.integers(0, w), rng.integers(0, h)
        points = [(x, y)]
        for _ in range(12):
            x, y = x + rng.integers(-30, 31), y + rng.integers(-6, 34)
            points.append((x, y))
        draw.line(points, fill=(40, 40, 40, 120), width=2)
    return scuffs(rng, image, 60, 70)


def plaster(seed, upper, lower, stripe):
    rng = np.random.default_rng(seed)
    w, h = 1600, 1280
    out = surface(rng, w, h, upper, [(250, 10), (40, 9), (7, 9), (2, 7)])
    split = int(h * 0.62)                              # dado 1.2 m above floor
    out[split:] += np.array(lower, np.float32) - np.array(upper, np.float32)
    out[split - 14:split + 14] = np.array(stripe)
    image = to_image(out)
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, h - 40, w, h], fill=(60, 58, 55))     # skirting board
    for x in (330, 1130):                                    # power sockets
        draw.rectangle([x, h - 170, x + 66, h - 124], fill=(235, 235, 228), outline=(90, 90, 90), width=3)
        for sx in (x + 18, x + 48):
            draw.ellipse([sx - 6, h - 153, sx + 6, h - 141], fill=(40, 40, 40))
    return scuffs(rng, image, 160, 60)


def wood(seed, w, h, colour, planks, vertical=False):
    rng = np.random.default_rng(seed)
    if vertical:
        w, h = h, w
    out = np.zeros((h, w, 3), np.float32)
    edges = np.linspace(0, h, planks + 1).astype(int)
    for top, bottom in zip(edges[:-1], edges[1:]):
        rows = bottom - top
        streaks = np.asarray(Image.fromarray(
            rng.random((rows, 12)).astype(np.float32)).resize((w, rows), Image.BICUBIC))
        fine = np.asarray(Image.fromarray(
            rng.random((rows, 80)).astype(np.float32)).resize((w, rows), Image.BICUBIC))
        out[top:bottom] = (np.array(colour) + rng.normal(0, 14)
                           + ((streaks - .5) * 60 + (fine - .5) * 30)[..., None])
        out[top:top + 3] = np.array(colour) * 0.35
        for _ in range(3):                             # knots
            kx, ky = rng.integers(40, w - 40), rng.integers(top, bottom)
            yy, xx = np.ogrid[:h, :w]
            d = np.hypot((xx - kx) / 2.2, yy - ky)
            mask = (d < 13) & (yy >= top) & (yy < bottom)
            out[mask] *= 0.55
    image = to_image(out)
    return image.transpose(Image.ROTATE_90) if vertical else image


def vinyl():
    rng = np.random.default_rng(31)
    n, tile = 1600, 200                                # 50 cm tiles
    out = surface(rng, n, n, (168, 170, 166), [(2, 12), (90, 6)])
    for r in range(n // tile):
        for c in range(n // tile):
            shift = rng.normal(0, 9) - (45 if rng.random() < 0.16 else 0)
            out[r * tile:(r + 1) * tile, c * tile:(c + 1) * tile] += shift
    image = to_image(out)
    draw = ImageDraw.Draw(image)
    for _ in range(9000):                              # terrazzo chips
        x, y = rng.integers(0, n, 2)
        s = rng.integers(1, 5)
        tone = int(rng.choice([60, 95, 215, 240]))
        draw.ellipse([x, y, x + s, y + s * rng.uniform(.5, 1.5)], fill=(tone, tone, tone - 10))
    for k in range(0, n, tile):
        draw.line([(k, 0), (k, n)], fill=(95, 95, 92), width=3)
        draw.line([(0, k), (n, k)], fill=(95, 95, 92), width=3)
    return scuffs(rng, image, 60, 50)


def carpet():
    rng = np.random.default_rng(32)
    n, tile = 1600, 200
    out = surface(rng, n, n, (74, 84, 104), [(2, 34), (5, 20), (120, 6)])
    for r in range(n // tile):
        for c in range(n // tile):
            block = out[r * tile:(r + 1) * tile, c * tile:(c + 1) * tile]
            block += rng.normal(0, 8)
            if rng.random() < 0.22:
                block += np.array([75, 38, -22], np.float32)
    return to_image(out)


def ceiling_tiles():
    rng = np.random.default_rng(33)
    n, tile = 960, 240                                 # 60 cm tiles
    out = surface(rng, n, n, (205, 205, 198), [(2, 14), (150, 7)])
    image = to_image(out)
    draw = ImageDraw.Draw(image)
    for _ in range(6000):                              # acoustic perforations
        x, y = rng.integers(0, n, 2)
        s = rng.integers(1, 4)
        draw.ellipse([x, y, x + s, y + s], fill=(105, 105, 100))
    for k in range(0, n, tile):
        draw.line([(k, 0), (k, n)], fill=(120, 120, 120), width=8)
        draw.line([(0, k), (n, k)], fill=(120, 120, 120), width=8)
    draw.ellipse([290, 520, 400, 640], outline=(165, 140, 100), width=6)   # water stain
    draw.rectangle([510, 30, 690, 210], fill=(150, 150, 150))              # air vent
    for y in range(44, 206, 18):
        draw.line([(516, y), (684, y)], fill=(55, 55, 55), width=7)
    return image


def cardboard():
    rng = np.random.default_rng(34)
    image = to_image(surface(rng, 512, 512, (172, 130, 84), [(3, 10), (90, 12)]))
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 225, 512, 285], fill=(196, 168, 120))               # tape
    draw.rectangle([40, 50, 230, 180], fill=(238, 238, 232), outline=(40, 40, 40), width=3)
    x = 55
    while x < 215:                                                         # barcode
        bar = int(rng.integers(2, 7))
        draw.rectangle([x, 110, x + bar, 165], fill=(20, 20, 20))
        x += bar + int(rng.integers(3, 8))
    for y in (65, 80, 95):
        draw.line([(55, y), (55 + int(rng.integers(70, 160)), y)], fill=(40, 40, 40), width=5)
    for x in (340, 420):                                                   # "this way up"
        draw.polygon([(x, 340), (x - 30, 385), (x + 30, 385)], fill=(50, 40, 30))
        draw.rectangle([x - 9, 385, x + 9, 460], fill=(50, 40, 30))
    return scuffs(rng, image, 40, 40)


def books(seed):
    rng = np.random.default_rng(seed)
    w, h = 1024, 300
    image = Image.new('RGB', (w, h), (28, 24, 20))
    draw = ImageDraw.Draw(image)
    x = 0
    while x < w:
        bw, bh = int(rng.integers(18, 52)), int(rng.integers(190, 285))
        colour = tuple(int(v) for v in rng.integers(35, 225, 3))
        light = tuple(min(255, v + 90) for v in colour)
        draw.rectangle([x, h - bh, x + bw - 2, h], fill=colour)
        for y in (h - bh + 18, h - 40):
            draw.rectangle([x + 2, y, x + bw - 4, y + 8], fill=light)
        for y in range(h - bh + 45, h - 60, 14):
            if rng.random() < 0.6:
                draw.line([(x + 7, y), (x + bw - 9, y)], fill=light, width=4)
        x += bw
    return image


def metal(seed, colour):
    rng = np.random.default_rng(seed)
    out = np.array(colour, np.float32) + (
        np.repeat(rng.normal(0, 7, (512, 1)), 512, axis=1) + noise(rng, 512, 512, 80, 10)
        + noise(rng, 512, 512, 2, 5))[..., None]
    return scuffs(rng, to_image(out), 70, 45)


def equipment():
    """Front panel of an instrument rack."""
    rng = np.random.default_rng(36)
    image = to_image(surface(rng, 512, 1024, (52, 55, 60), [(3, 7), (90, 7)]))
    draw = ImageDraw.Draw(image)
    y = 14
    while y < 960:
        unit = int(rng.choice([64, 96, 128]))
        tone = int(rng.integers(35, 120))
        draw.rectangle([18, y, 494, y + unit - 8], fill=(tone, tone, tone + 8), outline=(15, 15, 15), width=3)
        kind = rng.integers(0, 3)
        if kind == 0:
            for x in range(60, 440, 16):
                draw.line([(x, y + 12), (x, y + unit - 20)], fill=(12, 12, 12), width=6)
        elif kind == 1:
            draw.rectangle([50, y + 10, 230, y + unit - 18], fill=(20, 70, 75))
            pts = [(50 + i * 6, y + unit // 2 + int(rng.normal(0, unit / 9))) for i in range(30)]
            draw.line(pts, fill=(120, 255, 190), width=3)
            for x in range(270, 470, 44):
                draw.ellipse([x, y + 14, x + 28, y + 42], fill=(205, 205, 205), outline=(0, 0, 0))
        else:
            for x in range(50, 460, 24):
                led = [(40, 220, 80), (240, 180, 30), (230, 50, 40), (70, 70, 70)][rng.integers(0, 4)]
                draw.rectangle([x, y + 16, x + 13, y + 29], fill=led)
        y += unit
    return image


def poster(seed, w=720, h=1000):
    """A unique, corner-rich picture: a distinctive landmark for visual SLAM."""
    rng = np.random.default_rng(seed)

    def colour():
        return tuple(int(v) for v in rng.integers(20, 235, 3))

    image = Image.new('RGB', (w, h), tuple(int(v) for v in rng.integers(205, 250, 3)))
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 0, w, h // 7], fill=colour())
    x = 40
    while x < w - 90:                                      # headline blocks
        bw = int(rng.integers(20, 75))
        draw.rectangle([x, h // 28, x + bw, h // 9], fill=(245, 245, 240))
        x += bw + 14
    for _ in range(26):
        x, y = int(rng.integers(20, w - 180)), int(rng.integers(h // 6, int(h * .66)))
        sx, sy = (int(v) for v in rng.integers(35, 170, 2))
        shape = rng.integers(0, 3)
        if shape == 0:
            draw.rectangle([x, y, x + sx, y + sy], fill=colour(), outline=(15, 15, 15), width=3)
        elif shape == 1:
            draw.ellipse([x, y, x + sx, y + sy], fill=colour(), outline=(15, 15, 15), width=3)
        else:
            draw.polygon([(x, y + sy), (x + sx, y + sy), (x + sx // 2, y)], fill=colour())
    for column in (40, w // 2 + 15):                       # body text
        for y in range(int(h * .75), h - 40, 15):
            x = column
            while x < column + w // 2 - 90:
                word = int(rng.integers(10, 42))
                draw.line([(x, y), (x + word, y)], fill=(45, 45, 45), width=5)
                x += word + 9
    draw.rectangle([0, 0, w - 1, h - 1], outline=(25, 25, 25), width=12)
    return image


def whiteboard():
    rng = np.random.default_rng(37)
    image = to_image(surface(rng, 1400, 800, (238, 240, 240), [(200, 5), (3, 3)]))
    draw = ImageDraw.Draw(image)
    inks = [(25, 45, 160), (170, 25, 30), (20, 110, 50), (25, 25, 25)]
    for row in range(9):                                   # handwriting-like lines
        x, y = 60, 70 + row * 46
        while x < 560:
            pts = [(x + i * 6, y + int(rng.normal(0, 8))) for i in range(int(rng.integers(4, 13)))]
            draw.line(pts, fill=inks[row % 4], width=4)
            x = pts[-1][0] + 20
    boxes = [(680, 90), (930, 90), (1180, 90), (800, 330), (1080, 330)]
    for i, (x, y) in enumerate(boxes):                     # block diagram
        draw.rectangle([x, y, x + 160, y + 100], outline=inks[i % 4], width=6)
        draw.line([(x + 25, y + 40), (x + 130, y + 40)], fill=inks[3], width=5)
        draw.line([(x + 25, y + 66), (x + 95, y + 66)], fill=inks[3], width=5)
    for a, b in ((0, 1), (1, 2), (0, 3), (3, 4), (2, 4)):
        draw.line([(boxes[a][0] + 80, boxes[a][1] + 100), (boxes[b][0] + 80, boxes[b][1])],
                  fill=inks[0], width=5)
    pts = [(80 + i * 12, 660 + int(70 * np.sin(i / 5.0) * np.exp(-i / 60))) for i in range(100)]
    draw.line(pts, fill=inks[1], width=6)
    draw.line([(80, 750), (80, 540)], fill=inks[3], width=5)
    draw.line([(80, 750), (1290, 750)], fill=inks[3], width=5)
    return image


def window_view():
    rng = np.random.default_rng(38)
    w, h = 900, 720
    sky = np.linspace(0, 1, h)[:, None, None]
    image = to_image(np.tile((1 - sky) * np.array([120, 170, 230]) + sky * np.array([225, 235, 245]), (1, w, 1)))
    draw = ImageDraw.Draw(image)
    x = 0
    while x < w:                                           # skyline
        bw, bh = int(rng.integers(60, 150)), int(rng.integers(150, 430))
        tone = int(rng.integers(90, 170))
        draw.rectangle([x, h - bh, x + bw, h], fill=(tone, tone, tone + 10))
        for wy in range(h - bh + 15, h - 20, 32):
            for wx in range(x + 10, x + bw - 14, 24):
                draw.rectangle([wx, wy, wx + 12, wy + 18], fill=(60, 75, 95) if rng.random() < .7 else (250, 235, 170))
        x += bw
    for x in (0, w // 2, w):
        draw.rectangle([x - 14, 0, x + 14, h], fill=(238, 238, 235))
    for y in (0, h // 3, h):
        draw.rectangle([0, y - 14, w, y + 14], fill=(238, 238, 235))
    return image


def landing_pad():
    rng = np.random.default_rng(39)
    n = 800
    image = to_image(surface(rng, n, n, (58, 62, 68), [(3, 10), (120, 8)]))
    draw = ImageDraw.Draw(image)
    draw.ellipse([60, 60, n - 60, n - 60], outline=(245, 205, 40), width=32)
    for box in ([270, 220, 330, 580], [470, 220, 530, 580], [330, 370, 470, 430]):
        draw.rectangle(box, fill=(240, 240, 240))
    draw.polygon([(n // 2, 105), (n // 2 - 40, 175), (n // 2 + 40, 175)], fill=(225, 60, 45))
    for x0, y0 in ((0, 0), (n - 90, 0), (0, n - 90), (n - 90, n - 90)):   # unique corners
        for i in range(3):
            for j in range(3):
                if rng.random() < 0.55:
                    draw.rectangle([x0 + i * 30, y0 + j * 30, x0 + i * 30 + 29, y0 + j * 30 + 29],
                                   fill=(240, 240, 240))
    return image


def pegboard():
    rng = np.random.default_rng(40)
    w, h = 1024, 420
    image = to_image(surface(rng, w, h, (176, 142, 100), [(3, 9), (90, 8)]))
    draw = ImageDraw.Draw(image)
    for x in range(12, w, 24):
        for y in range(12, h, 24):
            draw.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(45, 35, 25))
    x = 40
    while x < w - 80:                                      # hanging tools
        length = int(rng.integers(130, 310))
        handle = tuple(int(v) for v in rng.integers(30, 230, 3))
        draw.rectangle([x + 10, 40, x + 22, 40 + length], fill=(150, 152, 158), outline=(50, 50, 50))
        draw.rectangle([x, 40 + length // 2, x + 32, 50 + length], fill=handle, outline=(20, 20, 20), width=2)
        draw.ellipse([x - 5, 25, x + 37, 70], fill=(120, 122, 128), outline=(40, 40, 40), width=3)
        x += int(rng.integers(60, 105))
    return image


def generate_textures():
    TEXTURES.mkdir(parents=True, exist_ok=True)
    images = {
        'brick_red': brick(1, (150, 74, 56), (176, 170, 160), 16),
        'brick_white': brick(2, (206, 202, 192), (150, 146, 138), 11),
        'concrete_wall': concrete(3, 1600, 1280, (150, 150, 146), 400),
        'floor_concrete': concrete(4, 1600, 1600, (124, 122, 118), 0),
        'plaster_blue': plaster(5, (206, 212, 214), (92, 128, 160), (38, 58, 88)),
        'plaster_green': plaster(6, (214, 208, 192), (112, 142, 116), (66, 78, 56)),
        'wood_panel': wood(7, 1600, 1280, (150, 106, 66), 16, vertical=True),
        'floor_vinyl': vinyl(),
        'floor_carpet': carpet(),
        'ceiling_tiles': ceiling_tiles(),
        'wood_light': wood(8, 1024, 512, (196, 158, 110), 4),
        'wood_dark': wood(9, 1024, 512, (104, 70, 46), 3),
        'metal_grey': metal(10, (150, 155, 160)),
        'metal_blue': metal(11, (62, 92, 132)),
        'cardboard': cardboard(),
        'books_a': books(12),
        'books_b': books(13),
        'equipment': equipment(),
        'whiteboard': whiteboard(),
        'window_view': window_view(),
        'landing_pad': landing_pad(),
        'pegboard': pegboard(),
    }
    for i, letter in enumerate('abcdef'):
        images[f'poster_{letter}'] = poster(50 + i)
    for name, image in images.items():
        image.filter(ImageFilter.GaussianBlur(0.4)).save(TEXTURES / f'{name}.jpg', quality=88)
    print(f'wrote {len(images)} textures')


# --------------------------------------------------------------------------
# Room shells
# --------------------------------------------------------------------------
class Mesh:
    """Collects quads and writes them as a Wavefront OBJ."""

    def __init__(self, tile):
        self.tile = tile
        self.lines = []
        self.count = 0
        self.normals = 0

    def quad(self, corners, normal, uv_axes):
        """Corners must be anticlockwise seen from the side `normal` points to."""
        for c in corners:
            self.lines.append('v {:.4f} {:.4f} {:.4f}'.format(*c))
        for c in corners:
            u, v = (c[axis] / size for axis, size in zip(uv_axes, self.tile))
            self.lines.append(f'vt {u:.4f} {v:.4f}')
        self.lines.append('vn {} {} {}'.format(*normal))
        self.normals += 1
        i, n = self.count, self.normals
        self.lines.append(f'f {i+1}/{i+1}/{n} {i+2}/{i+2}/{n} {i+3}/{i+3}/{n}')
        self.lines.append(f'f {i+1}/{i+1}/{n} {i+3}/{i+3}/{n} {i+4}/{i+4}/{n}')
        self.count += 4

    def box(self, lo, hi):
        (x0, y0, z0), (x1, y1, z1) = lo, hi
        self.quad([(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)], (0, -1, 0), (0, 2))
        self.quad([(x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)], (0, 1, 0), (0, 2))
        self.quad([(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)], (1, 0, 0), (1, 2))
        self.quad([(x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)], (-1, 0, 0), (1, 2))
        self.quad([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], (0, 0, 1), (0, 1))
        self.quad([(x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0)], (0, 0, -1), (0, 1))

    def write(self, path):
        # The real material comes from model.sdf; this one only keeps the OBJ
        # loader from warning that the mesh has none.
        (path.parent / 'surface.mtl').write_text('newmtl surface\nKd 1 1 1\n')
        header = ['mtllib surface.mtl', 'usemtl surface']
        path.write_text('\n'.join(header + self.lines) + '\n')


def wall_pieces(length, height, openings):
    """Split a wall into (start, end, bottom, top) pieces around its openings."""
    pieces, cursor = [], -length / 2
    for o in sorted(openings, key=lambda o: o['center']):
        left, right = o['center'] - o['width'] / 2, o['center'] + o['width'] / 2
        if left < cursor - 1e-6 or right > length / 2 + 1e-6:
            raise ValueError(f"opening {o['name']} overlaps another one or leaves the wall")
        if left > cursor:
            pieces.append((cursor, left, 0.0, height))
        if o['height'] < height:
            pieces.append((left, right, o['height'], height))
        cursor = right
    if cursor < length / 2:
        pieces.append((cursor, length / 2, 0.0, height))
    return pieces


def visual_sdf(name, texture, roughness=0.9):
    return f'''      <visual name="{name}_visual">
        <geometry><mesh><uri>model://{{model}}/meshes/{name}.obj</uri></mesh></geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
          <pbr><metal>
            <albedo_map>model://lab_materials/textures/{texture}.jpg</albedo_map>
            <roughness>{roughness}</roughness>
            <metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>
'''


def collision_sdf(name, lo, hi):
    centre = ' '.join(f'{(a + b) / 2:.4f}' for a, b in zip(lo, hi))
    size = ' '.join(f'{b - a:.4f}' for a, b in zip(lo, hi))
    return f'''      <collision name="{name}_collision">
        <pose>{centre} 0 0 0</pose>
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
'''


def generate_room(name, room, half_wall, tiles):
    folder = MODELS / name
    (folder / 'meshes').mkdir(parents=True, exist_ok=True)
    hx, hy, height = room['size'][0] / 2, room['size'][1] / 2, room['height']
    body = ''

    floor = Mesh(tiles[room['floor']])
    floor.quad([(-hx, -hy, 0), (hx, -hy, 0), (hx, hy, 0), (-hx, hy, 0)], (0, 0, 1), (0, 1))
    floor.write(folder / 'meshes' / 'floor.obj')
    body += visual_sdf('floor', room['floor'], 0.7)
    body += collision_sdf('floor', (-hx, -hy, -FLOOR_DEPTH), (hx, hy, 0))

    # A single face pointing down: solid from inside the room, but invisible
    # from above, so the Gazebo GUI can look into the building.
    ceiling = Mesh(tiles[room['ceiling']])
    ceiling.quad([(-hx, hy, height), (hx, hy, height), (hx, -hy, height), (-hx, -hy, height)],
                 (0, 0, -1), (0, 1))
    ceiling.write(folder / 'meshes' / 'ceiling.obj')
    body += visual_sdf('ceiling', room['ceiling'])
    body += collision_sdf('ceiling', (-hx, -hy, height), (hx, hy, height + CEILING_DEPTH))

    for side, wall in room['walls'].items():
        along_x = side in ('north', 'south')
        length = 2 * (hx if along_x else hy)
        edge = {'north': hy, 'south': -hy, 'east': hx, 'west': -hx}[side]
        inner = edge - half_wall if edge > 0 else edge + half_wall
        d0, d1 = sorted((edge, inner))
        mesh = Mesh(tiles[wall['texture']])
        for i, (a, b, z0, z1) in enumerate(wall_pieces(length, height, wall.get('openings', []))):
            lo = (a, d0, z0) if along_x else (d0, a, z0)
            hi = (b, d1, z1) if along_x else (d1, b, z1)
            mesh.box(lo, hi)
            body += collision_sdf(f'wall_{side}_{i}', lo, hi)
        mesh.write(folder / 'meshes' / f'wall_{side}.obj')
        body += visual_sdf(f'wall_{side}', wall['texture'])

    body = body.replace('{model}', name)
    (folder / 'model.sdf').write_text(f'''<?xml version="1.0"?>
<!-- Generated by scripts/generate_lab_assets.py from config/lab_rooms.yaml. Do not edit. -->
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{body}    </link>
  </model>
</sdf>
''')
    (folder / 'model.config').write_text(f'''<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Room shell generated from config/lab_rooms.yaml.</description>
</model>
''')
    print(f'wrote {name}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--rooms', action='store_true', help='only regenerate the room shells')
    args = parser.parse_args()
    config = yaml.safe_load((PACKAGE / 'config' / 'lab_rooms.yaml').read_text())
    if not args.rooms:
        generate_textures()
    for name, room in config['rooms'].items():
        generate_room(name, room, config['wall_thickness'] / 2, config['texture_size'])


if __name__ == '__main__':
    main()
