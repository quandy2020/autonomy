#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Validate the native Vista planner with AutoSim 3-D LiDAR.

The script drives the procedural AutoSim world with the same ``lidar_3d``
sensor model that publishes ``/points``, integrates the scans into a 2.5-D
occupancy lattice, and then asks the native Vista replay probe to plan to the
farthest measured free cell. Nothing here changes the planner or the map
contracts: the harness only produces sensor evidence and consumes the route.

Example::

    python3 src/autonomy/autosim/scripts/validate_far_planner_lidar.py \
        --out artifacts/far_planner_lidar
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import subprocess
import sys
import time
import zlib
from collections import deque
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
AUTOSIM_PACKAGE_ROOT = REPO_ROOT / "src/autonomy/autosim"
if str(AUTOSIM_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(AUTOSIM_PACKAGE_ROOT))
for _proto_python in (
    REPO_ROOT / "build/autonomy/automsgs/proto/gen/python",
    REPO_ROOT / "build/automsgs/proto/gen/python",
):
    if (_proto_python / "automsgs").is_dir() and str(_proto_python) not in sys.path:
        sys.path.insert(0, str(_proto_python))
DEFAULT_CONFIG = (
    REPO_ROOT / "src/autonomy/autosim/config/scenarios/coverage/far_planner_lidar.yaml"
)
DEFAULT_BINARY = REPO_ROOT / "build/autonomy/bin/autonomy_native_far_planner_test"

UNKNOWN = -1
FREE = 0
OCCUPIED = 1

# Palette mirrors the Autoviz markers published by FarGraphVisualizer.
NODE_COLOURS = {1: (0, 235, 242), 2: (250, 184, 41), 3: (217, 64, 217)}
FRONTIER_COLOUR = (51, 230, 89)
EDGE_COLOUR = (0, 199, 209)
CONTOUR_EDGE_COLOUR = (26, 158, 242)
ROUTE_COLOUR = (255, 140, 0)
START_COLOUR = (46, 204, 113)
GOAL_COLOUR = (52, 152, 219)


class OccupancyLattice:
    """Small 2-D lattice with the same three states as the native GridMap."""

    def __init__(self, width: int, height: int, resolution: float,
                 origin_x: float, origin_y: float) -> None:
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.data = np.full((self.height, self.width), UNKNOWN, dtype=np.int8)

    def cell_of(self, x: float, y: float) -> Tuple[int, int]:
        cx = int(math.floor((x - self.origin_x) / self.resolution))
        cy = int(math.floor((y - self.origin_y) / self.resolution))
        return cx, cy

    def center_of(self, cx: int, cy: int) -> Tuple[float, float]:
        return (
            self.origin_x + (cx + 0.5) * self.resolution,
            self.origin_y + (cy + 0.5) * self.resolution,
        )

    def inside(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.width and 0 <= cy < self.height

    def mark_free(self, cx: int, cy: int) -> None:
        if self.inside(cx, cy) and self.data[cy, cx] == UNKNOWN:
            self.data[cy, cx] = FREE

    def mark_occupied(self, cx: int, cy: int) -> None:
        if self.inside(cx, cy):
            self.data[cy, cx] = OCCUPIED

    def is_free(self, cx: int, cy: int) -> bool:
        return self.inside(cx, cy) and self.data[cy, cx] == FREE

    def clear_radius(self, cx: int, cy: int, radius_cells: int) -> bool:
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy > radius_cells * radius_cells:
                    continue
                if not self.is_free(cx + dx, cy + dy):
                    return False
        return True

    def integrate_ray(self, start: Tuple[float, float],
                      end: Tuple[float, float],
                      occupied_hit: bool) -> None:
        x0, y0 = self.cell_of(*start)
        x1, y1 = self.cell_of(*end)
        if not (self.inside(x0, y0) and self.inside(x1, y1)):
            return
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        step_x = 1 if x1 >= x0 else -1
        step_y = 1 if y1 >= y0 else -1
        error = dx - dy
        x, y = x0, y0
        while True:
            if x == x1 and y == y1:
                if occupied_hit:
                    self.mark_occupied(x, y)
                else:
                    self.mark_free(x, y)
                break
            self.mark_free(x, y)
            doubled = 2 * error
            if doubled > -dy:
                error -= dy
                x += step_x
            if doubled < dx:
                error += dx
                y += step_y

    def counts(self) -> Tuple[int, int, int]:
        return (
            int(np.count_nonzero(self.data == FREE)),
            int(np.count_nonzero(self.data == OCCUPIED)),
            int(np.count_nonzero(self.data == UNKNOWN)),
        )

    def write_vista2d(self, path: Path) -> None:
        lines = [f"VISTA2D 1", f"{self.width} {self.height} {self.resolution} "
                              f"{self.origin_x} {self.origin_y}"]
        symbols = np.full(self.data.shape, "0", dtype="U1")
        symbols[self.data == FREE] = "."
        symbols[self.data == OCCUPIED] = "#"
        lines.extend("".join(row) for row in symbols)
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_png(path: Path, rgb: np.ndarray) -> None:
    """Write an RGB PNG without optional image dependencies."""
    height, width, _ = rgb.shape
    raw = b"".join(
        b"\x00" + rgb[y].astype(np.uint8).tobytes() for y in range(height)
    )

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (
            struct.pack(">I", len(payload))
            + tag
            + payload
            + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)
        )

    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 6))
    png += chunk(b"IEND", b"")
    path.write_bytes(png)


def draw_route(path: Path, lattice: OccupancyLattice, route: Sequence[Tuple[float, float]],
               start: Tuple[float, float], goal: Tuple[float, float],
               scale: int = 4) -> None:
    palette = np.zeros((lattice.height, lattice.width, 3), dtype=np.uint8)
    palette[lattice.data == UNKNOWN] = (48, 48, 52)
    palette[lattice.data == FREE] = (235, 235, 232)
    palette[lattice.data == OCCUPIED] = (18, 18, 18)
    image = np.repeat(np.repeat(palette, scale, axis=0), scale, axis=1)

    def stamp(world: Tuple[float, float], colour: Tuple[int, int, int], radius: int) -> None:
        cx, cy = lattice.cell_of(*world)
        px = cx * scale + scale // 2
        py = cy * scale + scale // 2
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                x = px + dx
                y = py + dy
                if 0 <= y < image.shape[0] and 0 <= x < image.shape[1]:
                    image[y, x] = colour

    def line(first: Tuple[float, float], second: Tuple[float, float],
             colour: Tuple[int, int, int], radius: int) -> None:
        steps = max(2, int(math.hypot(second[0] - first[0], second[1] - first[1]) /
                           (lattice.resolution * 0.5)))
        for index in range(steps + 1):
            t = index / steps
            stamp((first[0] + (second[0] - first[0]) * t,
                   first[1] + (second[1] - first[1]) * t), colour, radius)

    for first, second in zip(route, route[1:]):
        line(first, second, (214, 48, 49), max(1, scale // 2))
    for pose in route:
        stamp(pose, (214, 48, 49), max(1, scale // 2))
    stamp(start, (46, 204, 113), scale)
    stamp(goal, (52, 152, 219), scale)
    write_png(path, image)


def read_graph(path: Path):
    """Parse the VISTAGRAPH dump emitted by the replay probe."""
    nodes = {}
    edges = []
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "N":
            nodes[int(parts[1])] = (
                float(parts[2]), float(parts[3]), int(parts[4]),
                int(parts[5]) == 1, int(parts[6]) == 1, int(parts[7]),
            )
        elif parts[0] == "E":
            edges.append((
                int(parts[1]), int(parts[2]), int(parts[5]) == 1,
                int(parts[8]) == 1, int(parts[9]) == 1,
            ))
    return nodes, edges


def draw_visibility_graph(path: Path, lattice: OccupancyLattice, nodes, edges,
                          route: Sequence[Tuple[float, float]],
                          start: Tuple[float, float], goal: Tuple[float, float],
                          zoom: Optional[Tuple[float, float, float, float]] = None,
                          scale: int = 4) -> None:
    """Render the same layers Autoviz shows: map, edges, vertices, route."""
    # FarGraphVisualizer caps the published edge markers; keep the same
    # representative density but always draw the corridor around the route.
    maximum_edges = 4000
    visible = [(a, b, contour) for a, b, valid, contour, _trajectory in edges
               if valid and a in nodes and b in nodes]
    stride = max(1, (len(visible) + maximum_edges - 1) // maximum_edges)

    def near_route(x: float, y: float) -> bool:
        for first, second in zip(route, route[1:]):
            dx = second[0] - first[0]
            dy = second[1] - first[1]
            length_squared = dx * dx + dy * dy
            if length_squared <= 1e-12:
                continue
            t = max(0.0, min(1.0, ((x - first[0]) * dx + (y - first[1]) * dy) /
                              length_squared))
            px = first[0] + dx * t
            py = first[1] + dy * t
            if math.hypot(x - px, y - py) <= 3.0:
                return True
        return False

    width, height = lattice.width, lattice.height
    canvas = np.zeros((height, width, 3), dtype=np.float64)
    canvas[lattice.data == UNKNOWN] = (28, 28, 32)
    canvas[lattice.data == FREE] = (58, 58, 62)
    canvas[lattice.data == OCCUPIED] = (8, 8, 8)

    def blend(x: int, y: int, colour, alpha: float) -> None:
        if 0 <= x < width and 0 <= y < height:
            canvas[y, x] = canvas[y, x] * (1.0 - alpha) + np.array(colour) * alpha

    def line(first, second, colour, alpha: float) -> None:
        ax, ay = lattice.cell_of(*first)
        bx, by = lattice.cell_of(*second)
        steps = max(abs(bx - ax), abs(by - ay), 1)
        for index in range(steps + 1):
            t = index / steps
            blend(int(round(ax + (bx - ax) * t)), int(round(ay + (by - ay) * t)),
                  colour, alpha)

    for index, (a, b, contour_edge) in enumerate(visible):
        if index % stride and not (near_route(*nodes[a][:2]) or
                                   near_route(*nodes[b][:2])):
            continue
        colour = CONTOUR_EDGE_COLOUR if contour_edge else EDGE_COLOUR
        line(nodes[a][:2], nodes[b][:2], colour, 0.55 if contour_edge else 0.28)

    # Autoviz vertex classes: convex, concave, pillar, frontier, other.
    for node in nodes.values():
        x, y, direct, frontier, _boundary, _contour = node
        if frontier:
            colour = FRONTIER_COLOUR
        else:
            colour = NODE_COLOURS.get(direct, (170, 170, 170))
        cx, cy = lattice.cell_of(x, y)
        blend(cx, cy, colour, 0.95)

    for first, second in zip(route, route[1:]):
        line(first, second, ROUTE_COLOUR, 1.0)
    for pose in route:
        cx, cy = lattice.cell_of(*pose)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                blend(cx + dx, cy + dy, ROUTE_COLOUR, 1.0)
    for point, colour in ((start, START_COLOUR), (goal, GOAL_COLOUR)):
        cx, cy = lattice.cell_of(*point)
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                blend(cx + dx, cy + dy, colour, 1.0)

    if zoom is not None:
        min_x, min_y, max_x, max_y = zoom
        x0, y0 = lattice.cell_of(min_x, min_y)
        x1, y1 = lattice.cell_of(max_x, max_y)
        x0, x1 = max(0, min(x0, x1)), min(width - 1, max(x0, x1))
        y0, y1 = max(0, min(y0, y1)), min(height - 1, max(y0, y1))
        canvas = canvas[y0:y1 + 1, x0:x1 + 1]
    image = np.repeat(np.repeat(np.clip(canvas, 0, 255).astype(np.uint8), scale, axis=0),
                      scale, axis=1)
    write_png(path, image)


class LidarExplorer:
    """Drive the AutoSim world and integrate its LiDAR into a 2.5-D lattice."""

    def __init__(self, world, sensors, lattice: OccupancyLattice,
                 ground_truth: OccupancyLattice, robot_radius: float,
                 max_scans: int, stride_beams: int, stride_rings: int) -> None:
        self.world = world
        self.lattice = lattice
        self.ground_truth = ground_truth
        self.robot_radius = float(robot_radius)
        self.max_scans = int(max_scans)
        self.stride_beams = max(1, int(stride_beams))
        self.stride_rings = max(1, int(stride_rings))
        lidar = sensors.get("lidar_3d", {}) if isinstance(sensors, dict) else {}
        horizontal = lidar.get("horizontal", {})
        vertical = lidar.get("vertical", {})
        self.h_min = float(horizontal.get("angle_min", -math.pi))
        self.h_max = float(horizontal.get("angle_max", math.pi))
        self.h_beams = int(horizontal.get("num_beams", 360))
        self.v_min = float(vertical.get("angle_min", -0.26))
        self.v_max = float(vertical.get("angle_max", 0.26))
        self.v_rings = int(vertical.get("num_rings", 16))
        self.range_max = float(lidar.get("range_max", 12.0))
        self.sensor_height = float(self.world.eye_height())
        self.frames = 0
        self.points = 0
        self.dead_frontiers: set[Tuple[int, int]] = set()

    def scan(self, yaw_offsets: Iterable[float] = ()) -> int:
        x, y, yaw = self.world.pose()
        added = 0
        offsets = list(yaw_offsets) or [0.0]
        for offset in offsets:
            self.world.set_pose(x, y, yaw + offset)
            points, _rings = self.world.lidar_points(
                self.h_min, self.h_max, self.h_beams,
                self.v_min, self.v_max, self.v_rings, self.range_max,
            )
            if points.size == 0:
                continue
            ring_ids = np.unique(np.linspace(0, max(0, self.v_rings - 1),
                                             max(1, self.v_rings // self.stride_rings)).astype(int))
            if ring_ids.size:
                keep = np.isin(_rings.astype(int), ring_ids)
                points = points[keep]
            points = points[:: self.stride_beams]
            cos_yaw = math.cos(yaw + offset)
            sin_yaw = math.sin(yaw + offset)
            world_x = x + cos_yaw * points[:, 0] - sin_yaw * points[:, 1]
            world_y = y + sin_yaw * points[:, 0] + cos_yaw * points[:, 1]
            world_z = self.sensor_height + points[:, 2]
            for px, py, pz in zip(world_x, world_y, world_z):
                blocking = 0.02 <= pz <= 1.20
                self.lattice.integrate_ray((x, y), (float(px), float(py)), blocking)
                added += 1
            self.points += int(points.shape[0])
            self.frames += 1
        self.world.set_pose(x, y, yaw)
        return added

    def collides(self, x: float, y: float) -> bool:
        radius_cells = max(1, int(math.ceil(self.robot_radius / self.ground_truth.resolution)))
        cx, cy = self.ground_truth.cell_of(x, y)
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy > radius_cells * radius_cells:
                    continue
                gx, gy = cx + dx, cy + dy
                if not self.ground_truth.inside(gx, gy):
                    return True
                if self.ground_truth.data[gy, gx] == OCCUPIED:
                    return True
        return False

    def nearest_frontier(self, origin: Tuple[int, int]) -> Optional[Tuple[int, int]]:
        height, width = self.lattice.data.shape
        visited = np.zeros_like(self.lattice.data, dtype=bool)
        queue = deque([origin])
        visited[origin[1], origin[0]] = True
        while queue:
            cx, cy = queue.popleft()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if not self.lattice.inside(nx, ny) or visited[ny, nx]:
                        continue
                    state = self.lattice.data[ny, nx]
                    if state == UNKNOWN:
                        if (nx, ny) in self.dead_frontiers:
                            continue
                        # A frontier cell that ground truth marks occupied is a
                        # wall face, not an unexplored opening.
                        if self.ground_truth.inside(nx, ny) and \
                                self.ground_truth.data[ny, nx] == OCCUPIED:
                            continue
                        neighbours_free = any(
                            self.lattice.is_free(nx + ox, ny + oy)
                            for ox, oy in ((1, 0), (-1, 0), (0, 1), (0, -1))
                        )
                        if neighbours_free:
                            return nx, ny
                        continue
                    if state != FREE:
                        continue
                    visited[ny, nx] = True
                    queue.append((nx, ny))
        return None

    def path_to(self, origin: Tuple[int, int],
                target: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
        parent = {origin: None}
        queue = deque([origin])
        while queue:
            current = queue.popleft()
            if current == target:
                break
            if target in parent:
                break
            cx, cy = current
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if (nx, ny) in parent or not self.lattice.inside(nx, ny):
                        continue
                    if (nx, ny) == target:
                        # The frontier itself is unmapped; it terminates the
                        # path but is never traversed as known free space.
                        parent[(nx, ny)] = current
                        break
                    if not self.lattice.is_free(nx, ny):
                        continue
                    parent[(nx, ny)] = current
                    queue.append((nx, ny))
        if target not in parent:
            return None
        path: List[Tuple[int, int]] = []
        node: Optional[Tuple[int, int]] = target
        while node is not None:
            path.append(node)
            node = parent[node]
        path.reverse()
        return path

    def explore(self, spawn: Tuple[float, float, float]) -> None:
        """Drive the world until the scan budget or the frontier supply ends."""
        self.world.set_pose(*spawn)
        self.scan((0.0, math.pi / 2, math.pi, 3 * math.pi / 2))
        stalls = 0
        while self.frames < self.max_scans and stalls < 30:
            target = self._next_target()
            if target is None:
                break
            stalls = 0 if self._drive_towards(target) else stalls + 1

    def _next_target(self) -> Optional[Tuple[int, int]]:
        """Nearest frontier, or the farthest reachable free cell as a fallback."""
        x, y, _yaw = self.world.pose()
        origin = self.lattice.cell_of(x, y)
        frontier = self.nearest_frontier(origin)
        if frontier is not None:
            return frontier
        return self.farthest_reachable_free(origin)

    def _reject_target(self, target: Tuple[int, int]) -> None:
        """Mark one target unusable and refresh the local observation."""
        self.dead_frontiers.add(target)
        self.scan((math.pi / 2, math.pi, 3 * math.pi / 2))

    def _drive_towards(self, target: Tuple[int, int]) -> bool:
        """Advance along the current free path; False when the target is blocked."""
        x, y, _yaw = self.world.pose()
        origin = self.lattice.cell_of(x, y)
        frontier = target if self.lattice.data[target[1], target[0]] == UNKNOWN else None
        path = self.path_to(origin, target)
        if not path or len(path) < 2:
            self._reject_target(target)
            return False
        blocked = [cell for cell in path[1:]
                   if self.collides(*self.lattice.center_of(*cell))]
        if blocked:
            # Rays grazed a thin wall: correct the lattice so the next frontier
            # search routes around it.
            for cell in blocked:
                self.lattice.mark_occupied(*cell)
            self._reject_target(target)
            return False
        moved = False
        for index, cell in enumerate(path[1:]):
            if self.frames >= self.max_scans:
                break
            wx, wy = self.lattice.center_of(*cell)
            if self.collides(wx, wy):
                self._reject_target(target)
                return False
            self.world.set_pose(wx, wy, math.atan2(wy - y, wx - x))
            # One scan every 0.5 m keeps the evidence dense without spending
            # the whole frame budget inside one corridor.
            if index % 5 == 0:
                self.scan((0.0,))
            x, y, _yaw = self.world.pose()
            moved = True
            if frontier is not None and cell == frontier:
                break
        if moved:
            self.scan((math.pi / 2, math.pi, 3 * math.pi / 2))
        return moved

    def farthest_reachable_free(self, origin: Tuple[int, int]) -> Optional[Tuple[int, int]]:
        """Pick the farthest free cell in the same connected free component."""
        parent = {origin: None}
        queue = deque([origin])
        farthest = origin
        best = 0.0
        ox, oy = self.lattice.center_of(*origin)
        while queue:
            current = queue.popleft()
            cx, cy = current
            wx, wy = self.lattice.center_of(cx, cy)
            distance = math.hypot(wx - ox, wy - oy)
            if distance > best:
                best = distance
                farthest = current
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if (nx, ny) in parent or not self.lattice.is_free(nx, ny):
                        continue
                    parent[(nx, ny)] = current
                    queue.append((nx, ny))
        return farthest if farthest != origin else None


def build_ground_truth(world, lattice: OccupancyLattice,
                       max_height: float = 1.2) -> None:
    volume = world.occupancy_volume()
    if volume is None:
        return
    occupied, origin, resolution = volume
    indices = np.argwhere(occupied)
    if indices.size == 0:
        return
    for ix, iy, iz in indices:
        z = origin[2] + (iz + 0.5) * resolution
        # Ground-plane voxels sit on z = 0; only the platform body band
        # (0.2 m .. 1.2 m) is a collision proxy for a differential robot.
        if z < 0.2 or z > max_height:
            continue
        wx = origin[0] + (ix + 0.5) * resolution
        wy = origin[1] + (iy + 0.5) * resolution
        lattice.mark_occupied(*lattice.cell_of(wx, wy))


def farthest_goal(lattice: OccupancyLattice, start: Tuple[float, float],
                  clearance: float) -> Optional[Tuple[float, float]]:
    radius_cells = max(1, int(math.ceil(clearance / lattice.resolution)))
    best: Optional[Tuple[float, float]] = None
    best_distance = -1.0
    for cy in range(lattice.height):
        for cx in range(lattice.width):
            if lattice.data[cy, cx] != FREE:
                continue
            wx, wy = lattice.center_of(cx, cy)
            distance = math.hypot(wx - start[0], wy - start[1])
            if distance <= best_distance:
                continue
            if not lattice.clear_radius(cx, cy, radius_cells):
                continue
            best = (wx, wy)
            best_distance = distance
    return best


def run(args: argparse.Namespace) -> int:
    from autosim.backends.registry import create_backend
    from autosim.runtime.settings import Config

    config_path = Path(args.config).resolve()
    config = Config.load(config_path)
    habitat = config.data["habitat"]
    world = create_backend(config.data)
    sensors = habitat.get("sensors", {})
    scenario = habitat.get("scenario", {})
    spawn = tuple(float(v) for v in habitat.get("spawn", [0.0, 0.0, 0.0]))

    resolution = float(args.resolution)
    half_x = float(scenario.get("x_length", 16.0)) / 2.0 + 1.0
    half_y = float(scenario.get("y_length", 16.0)) / 2.0 + 1.0
    origin_x = -half_x
    origin_y = -half_y
    width = int(math.ceil(2 * half_x / resolution))
    height = int(math.ceil(2 * half_y / resolution))
    lattice = OccupancyLattice(width, height, resolution, origin_x, origin_y)
    ground_truth = OccupancyLattice(width, height, resolution, origin_x, origin_y)
    build_ground_truth(world, ground_truth)

    explorer = LidarExplorer(
        world=world, sensors=sensors, lattice=lattice, ground_truth=ground_truth,
        robot_radius=args.robot_radius, max_scans=args.max_scans,
        stride_beams=args.stride_beams, stride_rings=args.stride_rings,
    )
    started = time.time()
    explorer.explore(spawn)
    elapsed = time.time() - started
    world.close()

    free, occupied, unknown = lattice.counts()
    goal = farthest_goal(lattice, (spawn[0], spawn[1]), args.goal_clearance)
    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    map_path = out_dir / "far_planner_lidar.map"
    lattice.write_vista2d(map_path)

    summary = {
        "config": str(config_path),
        "world": {
            "backend": habitat.get("backend"),
            "scenario": scenario.get("type"),
            "seed": scenario.get("seed"),
            "spawn": list(spawn),
            "resolution": resolution,
        },
        "lidar": {
            "frames": explorer.frames,
            "points": explorer.points,
            "beams": explorer.h_beams,
            "rings": explorer.v_rings,
            "range_max": explorer.range_max,
            "stride_beams": explorer.stride_beams,
            "stride_rings": explorer.stride_rings,
        },
        "map": {
            "width": width,
            "height": height,
            "free": free,
            "occupied": occupied,
            "unknown": unknown,
            "known_ratio": round((free + occupied) / max(1, free + occupied + unknown), 4),
        },
        "exploration_seconds": round(elapsed, 2),
        "planner": None,
        "planner_returncode": None,
    }
    if goal is None:
        summary["planner_error"] = "no measured free goal with the requested clearance"
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(json.dumps(summary, indent=2))
        return 1

    planner_json = out_dir / "far_planner_plan.json"
    route_path = out_dir / "far_planner_route.txt"
    graph_path = out_dir / "far_planner_graph.txt"
    command = [
        str(Path(args.binary).resolve()),
        "--vista-map", str(map_path),
        "--start", str(spawn[0]), str(spawn[1]),
        "--goal", str(goal[0]), str(goal[1]),
        "--json", str(planner_json),
        "--route", str(route_path),
        "--graph", str(graph_path),
    ]
    completed = subprocess.run(command, capture_output=True, text=True, timeout=args.timeout)
    summary["planner_returncode"] = completed.returncode
    if planner_json.exists():
        summary["planner"] = json.loads(planner_json.read_text(encoding="utf-8"))
    else:
        summary["planner_error"] = completed.stderr.strip() or completed.stdout.strip()

    route: List[Tuple[float, float]] = []
    if route_path.exists():
        for line in route_path.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) == 2:
                route.append((float(parts[0]), float(parts[1])))
    draw_route(out_dir / "far_planner_lidar.png", lattice, route,
               (spawn[0], spawn[1]), goal)
    if graph_path.exists():
        nodes, edges = read_graph(graph_path)
        start = (spawn[0], spawn[1])
        draw_visibility_graph(out_dir / "far_planner_graph.png", lattice, nodes, edges,
                              route, start, goal, scale=4)
        if route:
            xs = [pose[0] for pose in route]
            ys = [pose[1] for pose in route]
            pad = 2.0
            draw_visibility_graph(
                out_dir / "far_planner_graph_zoom.png", lattice, nodes, edges, route,
                start, goal,
                zoom=(min(xs) - pad, min(ys) - pad, max(xs) + pad, max(ys) + pad),
                scale=8)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if completed.returncode == 0 else 3


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--binary", default=str(DEFAULT_BINARY))
    parser.add_argument("--out", default=str(REPO_ROOT / "artifacts" / "far_planner_lidar"))
    parser.add_argument("--resolution", type=float, default=0.1)
    parser.add_argument("--robot-radius", type=float, default=0.2)
    parser.add_argument("--goal-clearance", type=float, default=0.35)
    parser.add_argument("--max-scans", type=int, default=140)
    parser.add_argument("--stride-beams", type=int, default=3)
    parser.add_argument("--stride-rings", type=int, default=2)
    parser.add_argument("--timeout", type=float, default=180.0)
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(run(parse_args()))
