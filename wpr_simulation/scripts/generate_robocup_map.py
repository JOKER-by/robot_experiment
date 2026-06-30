#!/usr/bin/env python3

from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def parse_pose(text: str) -> tuple[float, float, float, float, float, float]:
    parts = [float(v) for v in text.split()]
    if len(parts) < 6:
        parts.extend([0.0] * (6 - len(parts)))
    return tuple(parts[:6])


def rotate_point(x: float, y: float, yaw: float) -> tuple[float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return c * x - s * y, s * x + c * y


def load_rectangles(world_path: Path) -> list[dict[str, float]]:
    root = ET.parse(world_path).getroot()
    model = None
    for candidate in root.findall(".//model"):
        if candidate.get("name") == "RoboCup_Home":
            model = candidate
            break
    if model is None:
        raise RuntimeError("Could not find RoboCup_Home model in world file")

    model_pose = parse_pose(model.findtext("pose", default="0 0 0 0 0 0"))
    rects = []
    for link in model.findall("link"):
        size_text = link.findtext("./collision/geometry/box/size")
        if not size_text:
            continue

        size = [float(v) for v in size_text.split()[:3]]
        pose = parse_pose(link.findtext("pose", default="0 0 0 0 0 0"))
        x = model_pose[0] + pose[0]
        y = model_pose[1] + pose[1]
        yaw = model_pose[5] + pose[5]

        rects.append(
            {
                "x": x,
                "y": y,
                "yaw": yaw,
                "length": size[0],
                "width": size[1],
            }
        )

    if not rects:
        raise RuntimeError("No wall rectangles were found in the world file")
    return rects


def world_bounds(rects: list[dict[str, float]], margin: float) -> tuple[float, float, float, float]:
    xs = []
    ys = []
    for rect in rects:
        hl = rect["length"] / 2.0
        hw = rect["width"] / 2.0
        for px, py in ((-hl, -hw), (-hl, hw), (hl, -hw), (hl, hw)):
            rx, ry = rotate_point(px, py, rect["yaw"])
            xs.append(rect["x"] + rx)
            ys.append(rect["y"] + ry)
    return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin


def occupied(rect: dict[str, float], x: float, y: float) -> bool:
    dx = x - rect["x"]
    dy = y - rect["y"]
    c = math.cos(-rect["yaw"])
    s = math.sin(-rect["yaw"])
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    return abs(lx) <= rect["length"] / 2.0 and abs(ly) <= rect["width"] / 2.0


def write_pgm(path: Path, rects: list[dict[str, float]], bounds: tuple[float, float, float, float], resolution: float) -> None:
    min_x, max_x, min_y, max_y = bounds
    width = int(math.ceil((max_x - min_x) / resolution))
    height = int(math.ceil((max_y - min_y) / resolution))

    with path.open("w", encoding="ascii") as f:
        f.write("P2\n")
        f.write("# generated from robocup_home.world\n")
        f.write(f"{width} {height}\n")
        f.write("255\n")

        for row in range(height):
            y = max_y - (row + 0.5) * resolution
            values = []
            for col in range(width):
                x = min_x + (col + 0.5) * resolution
                cell = 254
                for rect in rects:
                    if occupied(rect, x, y):
                        cell = 0
                        break
                values.append(str(cell))
            f.write(" ".join(values) + "\n")


def write_yaml(path: Path, image_name: str, bounds: tuple[float, float, float, float], resolution: float) -> None:
    min_x, _, min_y, _ = bounds
    text = (
        f"image: {image_name}\n"
        f"resolution: {resolution:.6f}\n"
        f"origin: [{min_x:.6f}, {min_y:.6f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )
    path.write_text(text, encoding="ascii")


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate a static map for the RoboCup home world.")
    parser.add_argument(
        "--world",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "worlds" / "robocup_home.world",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "maps",
    )
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--margin", type=float, default=0.75)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    rects = load_rectangles(args.world)
    bounds = world_bounds(rects, args.margin)

    pgm_path = args.output_dir / "map.pgm"
    yaml_path = args.output_dir / "map.yaml"
    write_pgm(pgm_path, rects, bounds, args.resolution)
    write_yaml(yaml_path, pgm_path.name, bounds, args.resolution)
    print(f"wrote {pgm_path}")
    print(f"wrote {yaml_path}")


if __name__ == "__main__":
    main()
