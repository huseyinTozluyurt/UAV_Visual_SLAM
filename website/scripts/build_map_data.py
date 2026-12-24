#!/usr/bin/env python3
"""Build the 3D view and the two map pictures of the website from a saved map.

Run it from the website folder. The enhanced map comes from the notebook
03_map_enhancement_ml.ipynb. Needs numpy, scipy and pillow.

    python3 scripts/build_map_data.py ../maps/map_2026-12-23_23-12-57

map.bin (little endian):
    3 x uint32      number of SLAM points, enhanced points and flight poses
    points          int16 x, y, z in mm; uint8 time of flight (0 to 255); uint8 kind
                    kind: 0 floor, 2 wall, 3 object, 4 SLAM point
    flight poses    float32 time in s, x, y, z in m
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree

CEILING = 3.0            # m, higher points are left out so that the rooms are visible
ENHANCED_POINTS = 60_000
SITE = Path(__file__).resolve().parent.parent
BLUE, WHITE, YELLOW, ORANGE = '#1238a8', '#ffffff', '#ffc526', '#ff9447'

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('map', type=Path)
parser.add_argument('--enhanced', type=Path, help='enhanced_map.npz (default: in the map folder)')
args = parser.parse_args()

raw = np.loadtxt(args.map / 'points.pcd', skiprows=11)[:, :3]
enhanced = np.load(args.enhanced or args.map / 'enhanced' / 'enhanced_map.npz')
flight = np.loadtxt(args.map / 'trajectory.tum')[1:, :4]      # the first pose is long before takeoff
flight[:, 0] -= flight[0, 0]
nearest = cKDTree(flight[:, 1:])


def pack(xyz, kind):
    out = np.zeros(len(xyz), dtype=[('xyz', '<i2', 3), ('time', 'u1'), ('kind', 'u1')])
    out['xyz'] = np.round(xyz * 1000)
    out['time'] = np.round(255 * flight[nearest.query(xyz)[1], 0] / flight[-1, 0])
    out['kind'] = kind
    return out.tobytes()


slam = raw[raw[:, 2] < CEILING]
xyz, kind = enhanced['xyz'], enhanced['kind']
show = np.flatnonzero(kind != 1)
show = np.random.default_rng(42).choice(show, ENHANCED_POINTS, replace=False)
(SITE / 'public' / 'data').mkdir(exist_ok=True)
(SITE / 'public' / 'data' / 'map.bin').write_bytes(
    np.array([len(slam), len(show), len(flight)], '<u4').tobytes() + pack(slam, 4) + pack(xyz[show], kind[show])
    + flight.astype('<f4').tobytes())


def picture(name, layers):
    """The map from above, drawn at twice the size and then reduced."""
    scale, size = 130, (2400, 1800)
    image = Image.new('RGB', size, BLUE)
    draw = ImageDraw.Draw(image)
    centre = np.array([4.2, 3.7])
    pixels = lambda p: (p[:, :2] - centre) * [scale / 1.25, -scale / 1.25] + np.array(size) / 2
    for points, colour, radius in layers:
        for x, y in pixels(points):
            draw.ellipse((x - radius, y - radius, x + radius, y + radius), fill=colour)
    draw.line([tuple(p) for p in pixels(flight[:, 1:])], fill=YELLOW, width=9, joint='curve')
    image.resize((1200, 900), Image.LANCZOS).save(SITE / 'public' / 'figures' / name, quality=86)


def slab(points):
    """A slice below the door frames, so that doorways show as gaps."""
    return points[(points[:, 2] > 0.3) & (points[:, 2] < 1.9)]


picture('step-map.jpg', [(slab(raw), WHITE, 2.6)])
picture('step-enhance.jpg', [(slab(xyz[kind == 3]), ORANGE, 3), (slab(xyz[kind == 2]), WHITE, 5)])
