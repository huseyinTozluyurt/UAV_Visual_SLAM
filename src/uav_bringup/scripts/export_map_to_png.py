
#!/usr/bin/env python3

"""
ORB Visual SLAM - PCD to PNG Map Exporter

Input:
    points.pcd (ASCII PCD 0.7)

Outputs:
    map.png
    map_xy.png
    map_xz.png
    map_yz.png
    map_export.yaml
"""

import argparse
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw


# --------------------------------------------------
# 1. Load ASCII PCD
# --------------------------------------------------

def load_pcd(file_path):

    print(f"[INFO] Loading PCD: {file_path}")

    with open(file_path, "r") as file:

        while True:

            line = file.readline()

            if not line:
                raise ValueError("Invalid PCD: DATA declaration not found.")

            if line.strip().startswith("DATA"):
                data_format = line.strip().split()[1].lower()
                break

    if data_format != "ascii":
        raise ValueError(
            f"Expected ASCII PCD, received: {data_format}"
        )

    points = np.loadtxt(file_path, skiprows=11, dtype=np.float32)

    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("Expected at least three columns: x, y, z.")

    points = points[:, :3]

    points = points[np.isfinite(points).all(axis=1)]

    print(f"[INFO] Loaded {len(points)} points.")

    return points


# --------------------------------------------------
# 2. Project 3D points onto 2D planes
# --------------------------------------------------

def project_points(points, plane):

    projections = {
        "xy": points[:, [0, 1]],
        "xz": points[:, [0, 2]],
        "yz": points[:, [1, 2]],
    }

    return projections[plane]


# --------------------------------------------------
# 3. Generate PNG
# --------------------------------------------------

def create_png(
    points_2d,
    output_path,
    resolution=0.05,
    padding=1.0,
    point_radius=1
):

    min_coords = points_2d.min(axis=0) - padding
    max_coords = points_2d.max(axis=0) + padding

    dimensions = np.ceil(
        (max_coords - min_coords) / resolution
    ).astype(int) + 1

    width, height = dimensions

    print(
        f"[INFO] Generating {output_path.name}: "
        f"{width} x {height}"
    )

    image = Image.new("L", (width, height), 255)
    draw = ImageDraw.Draw(image)

    # Convert coordinates from meters to pixels.
    pixel_x = np.rint(
        (points_2d[:, 0] - min_coords[0]) / resolution
    ).astype(int)

    pixel_y = height - 1 - np.rint(
        (points_2d[:, 1] - min_coords[1]) / resolution
    ).astype(int)

    for x, y in zip(pixel_x, pixel_y):

        draw.ellipse(
            (
                x - point_radius,
                y - point_radius,
                x + point_radius,
                y + point_radius
            ),
            fill=0
        )

    image.save(output_path)

    metadata = {
        "resolution": float(resolution),
        "width": int(width),
        "height": int(height),
        "origin": [
            float(min_coords[0]),
            float(min_coords[1])
        ],
        "max_coordinates": [
            float(max_coords[0]),
            float(max_coords[1])
        ],
        "projection": None,
        "coordinate_units": "meters",
        "image_format": "PNG"
    }

    return metadata


# --------------------------------------------------
# 4. Main
# --------------------------------------------------

def main():

    parser = argparse.ArgumentParser(
        description="Export ORB-SLAM PCD maps to PNG."
    )

    parser.add_argument(
        "--input",
        type=Path,
        required=True
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None
    )

    parser.add_argument(
        "--plane",
        choices=["xy", "xz", "yz"],
        default="xy"
    )

    parser.add_argument(
        "--resolution",
        type=float,
        default=0.05
    )

    parser.add_argument(
        "--padding",
        type=float,
        default=1.0
    )

    parser.add_argument(
        "--point-radius",
        type=int,
        default=1
    )

    args = parser.parse_args()

    if not args.input.exists():
        raise FileNotFoundError(args.input)

    if args.resolution <= 0:
        raise ValueError("Resolution must be positive.")

    if args.padding < 0 or args.point_radius < 0:
        raise ValueError("Padding and point radius must be non-negative.")

    output_dir = args.output_dir or args.input.parent

    output_dir.mkdir(parents=True, exist_ok=True)

    # Load 3D reconstructed landmarks
    points = load_pcd(args.input)

    # Print coordinate boundaries
    print("\n[INFO] 3D Coordinate Boundaries")

    for axis, values in zip(
        ["X", "Y", "Z"],
        points.T
    ):
        print(
            f"{axis}: min={values.min():.3f}, "
            f"max={values.max():.3f}"
        )

    # Generate all three diagnostic projections
    for plane in ["xy", "xz", "yz"]:

        projected = project_points(points, plane)

        output_path = output_dir / f"map_{plane}.png"

        create_png(
            projected,
            output_path,
            args.resolution,
            args.padding,
            args.point_radius
        )

    # Generate the selected primary map
    selected_points = project_points(points, args.plane)

    map_path = output_dir / "map.png"

    metadata = create_png(
        selected_points,
        map_path,
        args.resolution,
        args.padding,
        args.point_radius
    )

    metadata["projection"] = args.plane.upper()

    metadata_path = output_dir / "map_export.yaml"

    with open(metadata_path, "w") as file:
        yaml.safe_dump(metadata, file, sort_keys=False)

    print("\n========== EXPORT COMPLETE ==========")
    print(f"Input:       {args.input}")
    print(f"Output:      {output_dir}")
    print(f"Points:      {len(points)}")
    print(f"Projection:  {args.plane.upper()}")
    print(f"Resolution:  {args.resolution} m/pixel")
    print("======================================")


if __name__ == "__main__":
    main()
