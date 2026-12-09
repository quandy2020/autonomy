#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
"""Render FAR graph growth and contour convex hulls from AutoSim LiDAR.

The normal ``validate_vista_lidar.py`` probe builds one graph from the final
map. This tool keeps the same sensor/backend configuration but snapshots the
occupancy lattice at several scan counts, rebuilds the native FAR graph for
each snapshot, and renders a labeled incremental figure. It also overlays the
convex hull of each retained obstacle contour and the explored-node envelope.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import validate_vista_lidar as vista

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError as error:  # pragma: no cover - environment guard
    raise SystemExit("Pillow is required for incremental rendering") from error


class SnapshotExplorer(vista.LidarExplorer):
    """LidarExplorer that records lattice copies at requested scan counts."""

    def __init__(self, *args, checkpoints: Sequence[int], **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._checkpoints = sorted(set(int(v) for v in checkpoints if int(v) > 0))
        self.snapshots: List[Tuple[int, np.ndarray]] = []

    def scan(self, yaw_offsets: Iterable[float] = ()) -> int:
        added = super().scan(yaw_offsets)
        while self._checkpoints and self.frames >= self._checkpoints[0]:
            self.snapshots.append((self.frames, self.lattice.data.copy()))
            self._checkpoints.pop(0)
        return added


def _hull(points: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Monotonic-chain convex hull, counter-clockwise, without collinear points."""
    unique = sorted(set((float(x), float(y)) for x, y in points))
    if len(unique) < 3:
        return unique

    def cross(origin, first, second):
        return ((first[0] - origin[0]) * (second[1] - origin[1]) -
                (first[1] - origin[1]) * (second[0] - origin[0]))

    lower = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def _polygon_area(points: Sequence[Tuple[float, float]]) -> float:
    """Absolute shoelace area of an ordered polygon."""
    if len(points) < 3:
        return 0.0
    twice = 0.0
    for first, second in zip(points, list(points[1:]) + [points[0]]):
        twice += first[0] * second[1] - second[0] * first[1]
    return abs(twice) * 0.5


def read_polygons(path: Path):
    """Read the exact FARPOLY dump."""
    polygons = []
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if not parts or parts[0] != "P":
            continue
        count = int(parts[5])
        values = [float(value) for value in parts[6:6 + 2 * count]]
        if len(values) != 2 * count:
            continue
        polygons.append({
            "id": int(parts[1]),
            "hole": int(parts[2]) == 1,
            "pillar": int(parts[3]) == 1,
            "robot_inside": int(parts[4]) == 1,
            "vertices": list(zip(values[0::2], values[1::2])),
        })
    return polygons


def _pixel(point: Tuple[float, float], lattice: vista.OccupancyLattice,
           scale: int) -> Tuple[int, int]:
    """World point to PIL pixel; PNG rows increase downward, world Y upward."""
    cx, cy = lattice.cell_of(point[0], point[1])
    return int(round(cx * scale)), int(round((lattice.height - cy) * scale))


def _font(size: int):
    for name in ("DejaVuSans.ttf", "LiberationSans-Regular.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def _overlay_hulls(image: Image.Image, lattice: vista.OccupancyLattice,
                    polygons, scale: int, label: str) -> Image.Image:
    """Draw exact contour boundaries, compact hulls and node envelope."""
    image = image.convert("RGBA")
    overlay = Image.new("RGBA", image.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    for entry in polygons:
        vertices = entry["vertices"]
        if len(vertices) < 3:
            continue
        # The boundary is the exact polygon. Do not replace it by a hull.
        if entry["hole"] or entry["robot_inside"]:
            colour = (90, 160, 230, 130)
            width = 1
        elif entry["pillar"]:
            colour = (220, 80, 220, 220)
            width = max(1, scale // 2)
        else:
            colour = (0, 210, 230, 215)
            width = max(1, scale // 2)
        boundary = [_pixel(point, lattice, scale) for point in vertices]
        draw.line(boundary + [boundary[0]], fill=colour, width=width)

        # Hull only when the contour is a compact obstacle. A connected wall
        # network or enclosing ring would otherwise tint free space.
        if entry["hole"] or entry["robot_inside"] or entry["pillar"]:
            continue
        if len(vertices) > 40:
            continue
        hull = _hull(vertices)
        if len(hull) < 3:
            continue
        polygon_area = _polygon_area(vertices)
        hull_area = _polygon_area(hull)
        width = max(point[0] for point in hull) - min(point[0] for point in hull)
        height = max(point[1] for point in hull) - min(point[1] for point in hull)
        if (hull_area < 0.12 or hull_area > 1.5 or width > 2.5 or height > 2.5 or
                (polygon_area > 1e-6 and hull_area > 2.0 * polygon_area + 0.1)):
            continue
        hull_pixels = [_pixel(point, lattice, scale) for point in hull]
        draw.polygon(hull_pixels, fill=(255, 145, 32, 36),
                     outline=(255, 145, 32, 225))
        draw.line(hull_pixels + [hull_pixels[0]], fill=(255, 170, 48, 225),
                  width=max(1, scale // 2))

    image = Image.alpha_composite(image, overlay)
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((10, 10, 250, 48), radius=7, fill=(0, 0, 0, 180))
    draw.text((20, 18), label, font=_font(22), fill=(255, 255, 255, 255))
    return image.convert("RGB")


def _render_panel(base: Path, panel: Path, lattice: vista.OccupancyLattice,
                  nodes, edges, polygons, start, goal, scale: int, label: str) -> None:
    vista.draw_visibility_graph(base, lattice, nodes, edges, [],
                                (start[0], start[1]), goal,
                                scale=scale)
    image = Image.open(base)
    _overlay_hulls(image, lattice, polygons, scale, label).save(panel)


def _compose(panels: Sequence[Tuple[str, Path]], out: Path, title: str) -> None:
    images = [(label, Image.open(path).convert("RGB")) for label, path in panels]
    width = max(image.width for _, image in images)
    height = max(image.height for _, image in images)
    columns = 2
    rows = int(math.ceil(len(images) / columns))
    header = 76
    footer = 64
    canvas = Image.new("RGB", (width * columns, header + height * rows + footer),
                       (18, 18, 22))
    draw = ImageDraw.Draw(canvas)
    draw.text((24, 20), title, font=_font(28), fill=(245, 245, 250))
    for index, (label, image) in enumerate(images):
        x = (index % columns) * width
        y = header + (index // columns) * height
        canvas.paste(image, (x, y))
        draw.rectangle((x, y, x + width - 1, y + height - 1), outline=(55, 55, 65))
    draw.text((24, header + height * rows + 20),
              "cyan/magenta: exact contour boundary   orange: compact obstacle hull",
              font=_font(18), fill=(220, 220, 225))
    canvas.save(out)


def _plan_snapshot(binary: Path, map_path: Path, start, goal, graph_path: Path,
                   polygon_path: Path, plan_path: Path, timeout: float):
    command = [str(binary), "--vista-map", str(map_path),
               "--start", str(start[0]), str(start[1]),
               "--goal", str(goal[0]), str(goal[1]),
               "--graph", str(graph_path), "--polygons", str(polygon_path),
               "--json", str(plan_path)]
    subprocess.run(command, check=False, capture_output=True, text=True, timeout=timeout)
    return vista.read_graph(graph_path)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(vista.DEFAULT_CONFIG))
    parser.add_argument("--binary", default=str(vista.DEFAULT_BINARY))
    parser.add_argument("--out", required=True)
    parser.add_argument("--checkpoints", default="8,24,60,120,141")
    parser.add_argument("--scale", type=int, default=3)
    parser.add_argument("--resolution", type=float, default=0.1)
    parser.add_argument("--robot-radius", type=float, default=0.30)
    parser.add_argument("--goal-clearance", type=float, default=0.45)
    parser.add_argument("--max-scans", type=int, default=160)
    parser.add_argument("--stride-beams", type=int, default=3)
    parser.add_argument("--stride-rings", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=30.0)
    return parser.parse_args(argv)


def run(args: argparse.Namespace) -> int:
    from autosim.backends.registry import create_backend
    from autosim.runtime.settings import Config

    config = Config.load(Path(args.config).resolve())
    habitat = config.data["habitat"]
    sensors = habitat.get("sensors", {})
    scenario = habitat.get("scenario", {})
    spawn = tuple(float(v) for v in habitat.get("spawn", [0.0, 0.0, 0.0]))
    world = create_backend(config.data)

    half_x = float(scenario.get("x_length", 16.0)) / 2.0 + 1.0
    half_y = float(scenario.get("y_length", 16.0)) / 2.0 + 1.0
    resolution = float(args.resolution)
    lattice = vista.OccupancyLattice(
        int(math.ceil(2 * half_x / resolution)),
        int(math.ceil(2 * half_y / resolution)), resolution, -half_x, -half_y)
    ground_truth = vista.OccupancyLattice(
        lattice.width, lattice.height, resolution, -half_x, -half_y)
    vista.build_ground_truth(world, ground_truth)

    checkpoints = [int(value) for value in args.checkpoints.split(",") if value]
    explorer = SnapshotExplorer(
        world=world, sensors=sensors, lattice=lattice, ground_truth=ground_truth,
        robot_radius=args.robot_radius, max_scans=args.max_scans,
        stride_beams=args.stride_beams, stride_rings=args.stride_rings,
        checkpoints=checkpoints)
    explorer.explore(spawn)
    world.close()

    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    frames_dir = out_dir / "frames"
    frames_dir.mkdir(exist_ok=True)
    panels = []
    records = []
    for index, (frame, data) in enumerate(explorer.snapshots):
        snapshot = vista.OccupancyLattice(lattice.width, lattice.height,
                                          lattice.resolution, lattice.origin_x,
                                          lattice.origin_y)
        snapshot.data = data.copy()
        map_path = frames_dir / f"frame_{index:02d}.map"
        graph_path = frames_dir / f"frame_{index:02d}.graph.txt"
        polygon_path = frames_dir / f"frame_{index:02d}.polygons.txt"
        plan_path = frames_dir / f"frame_{index:02d}.json"
        snapshot.write_vista2d(map_path)
        goal = vista.farthest_goal(snapshot, (spawn[0], spawn[1]), args.goal_clearance)
        if goal is None:
            goal = (spawn[0], spawn[1])
        nodes, edges = _plan_snapshot(Path(args.binary), map_path, spawn, goal,
                                      graph_path, polygon_path, plan_path,
                                      args.timeout)
        polygons = read_polygons(polygon_path) if polygon_path.exists() else []
        base = frames_dir / f"frame_{index:02d}.base.png"
        panel = frames_dir / f"frame_{index:02d}.png"
        _render_panel(base, panel, snapshot, nodes, edges, polygons, spawn, goal,
                      args.scale, f"{frame} scans")
        panels.append((f"{frame} scans", panel))
        records.append({"frame": frame, "nodes": len(nodes),
                        "edges": len(edges), "polygons": len(polygons),
                        "goal": list(goal), "map": str(map_path),
                        "graph": str(graph_path),
                        "polygon_dump": str(polygon_path)})

    _compose(panels, out_dir / "far_planner_incremental.png",
             "FAR visibility graph: incremental growth + contour convex hulls")
    if panels:
        images = [Image.open(path).convert("RGB") for _, path in panels]
        images[0].save(out_dir / "far_planner_incremental.gif",
                       save_all=True, append_images=images[1:], duration=900, loop=0)
    (out_dir / "incremental.json").write_text(
        json.dumps({"checkpoints": records}, indent=2), encoding="utf-8")
    print(json.dumps({"frames": records, "figure": str(out_dir / "far_planner_incremental.png")},
                     indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(run(parse_args()))
