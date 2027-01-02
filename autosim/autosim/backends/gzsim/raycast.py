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

"""High-performance vectorized AABB raycaster with cluster broad-phase and ray caching.

Zero Gazebo dependency — usable standalone and independently benchmarkable.
"""

from __future__ import annotations

import math
from typing import Any, Sequence

import numpy as np

# Semantic class IDs for raycast semantic output
SEMANTIC_SKY = 0
SEMANTIC_GROUND = 1
SEMANTIC_WALL = 2
SEMANTIC_DYNAMIC = 3


def ray_aabb_scalar(
    origin: np.ndarray,
    direction: np.ndarray,
    box: tuple[float, float, float, float, float, float],
) -> float:
    """Nearest positive hit distance against one axis-aligned box, else ``nan``."""
    cx, cy, cz, sx, sy, sz = box
    bmin = (cx - sx, cy - sy, cz - sz)
    bmax = (cx + sx, cy + sy, cz + sz)
    tmin = 0.0
    tmax = float("inf")
    for i in range(3):
        d = float(direction[i])
        o = float(origin[i])
        if abs(d) < 1e-12:
            if o < bmin[i] or o > bmax[i]:
                return float("nan")
            continue
        inv = 1.0 / d
        t1 = (bmin[i] - o) * inv
        t2 = (bmax[i] - o) * inv
        lo, hi = (t1, t2) if t1 <= t2 else (t2, t1)
        tmin = max(tmin, lo)
        tmax = min(tmax, hi)
        if tmin > tmax:
            return float("nan")
    if tmax < 0.0:
        return float("nan")
    hit = tmin if tmin > 1e-6 else tmax
    if hit <= 1e-6:
        return float("nan")
    return float(hit)


def _slab_intersect(
    d_min: np.ndarray,
    d_max: np.ndarray,
    dirs: np.ndarray,
    *,
    entry_only: bool = False,
) -> np.ndarray:
    """Vectorized ray-AABB slab intersection.

    Args:
        d_min: ``(M, 3)`` ``box_min - origin``
        d_max: ``(M, 3)`` ``box_max - origin``
        dirs: ``(K, 3)`` unit ray directions
        entry_only: When ``True`` (broad-phase culling), return ``max(0, tmin)``
            so origins inside a cluster AABB yield ``0.0`` instead of exit ``tmax``.

    Returns:
        ``(K, M)`` float64 hit distances (``inf`` for misses).
    """
    k = dirs.shape[0]
    m = d_min.shape[0]
    tmin = np.zeros((k, m), dtype=np.float64)
    tmax = np.full((k, m), np.inf, dtype=np.float64)
    for axis in range(3):
        da = dirs[:, axis : axis + 1]
        parallel = np.abs(da) < 1e-12
        safe_d = np.where(parallel, 1.0, da)
        inv = 1.0 / safe_d
        t1 = d_min[None, :, axis] * inv
        t2 = d_max[None, :, axis] * inv
        lo = np.minimum(t1, t2)
        hi = np.maximum(t1, t2)
        outside = (d_min[None, :, axis] > 0.0) | (d_max[None, :, axis] < 0.0)
        lo = np.where(parallel, np.where(outside, np.inf, -np.inf), lo)
        hi = np.where(parallel, np.where(outside, -np.inf, np.inf), hi)
        np.maximum(tmin, lo, out=tmin)
        np.minimum(tmax, hi, out=tmax)
    hit_mask = (tmax >= tmin) & (tmax > 1e-6)
    if entry_only:
        return np.where(hit_mask, np.maximum(tmin, 0.0), np.inf)
    hit_t = np.where(tmin > 1e-6, tmin, tmax)
    return np.where(hit_mask & (hit_t > 1e-6), hit_t, np.inf)


class BoxRaycaster:
    """Accelerated ray-box intersector and synthetic camera renderer.

    Features:
    - Spatially sorted 16-box AABB clusters for broad-phase culling on dense scenes.
    - Cached local unit ray tables for pinhole and equirectangular cameras
      (per-frame work is reduced to a single 3x3 rotation matmul + ray cast).
    - Uniform dynamic-traffic fusion across every sensor modality.
    """

    CLUSTER_SIZE = 16

    def __init__(
        self,
        boxes: Sequence[tuple[float, float, float, float, float, float]] = (),
    ) -> None:
        self._pinhole_cache: dict[tuple[int, int, float, float, int], np.ndarray] = {}
        self._equirect_cache: dict[tuple[int, int], np.ndarray] = {}
        self.set_boxes(boxes)

    def set_boxes(
        self, boxes: Sequence[tuple[float, float, float, float, float, float]]
    ) -> None:
        """Index static boxes and build spatial broad-phase clusters."""
        self.boxes = list(boxes)
        if not self.boxes:
            self.box_min = np.zeros((0, 3), dtype=np.float64)
            self.box_max = np.zeros((0, 3), dtype=np.float64)
            self._cluster_min = np.zeros((0, 3), dtype=np.float64)
            self._cluster_max = np.zeros((0, 3), dtype=np.float64)
            self._cluster_slices: list[tuple[int, int]] = []
            return

        arr = np.asarray(self.boxes, dtype=np.float64).reshape(-1, 6)
        # Spatial sort by Morton-like interleaved XY order so clusters are tight.
        cx, cy = arr[:, 0], arr[:, 1]
        order = np.lexsort((np.floor(cy * 0.5), np.floor(cx * 0.5)))
        arr = arr[order]
        self.box_min = arr[:, :3] - arr[:, 3:]
        self.box_max = arr[:, :3] + arr[:, 3:]

        n = arr.shape[0]
        cs = self.CLUSTER_SIZE
        cmin = []
        cmax = []
        slices = []
        for s in range(0, n, cs):
            e = min(n, s + cs)
            cmin.append(np.min(self.box_min[s:e], axis=0))
            cmax.append(np.max(self.box_max[s:e], axis=0))
            slices.append((s, e))
        self._cluster_min = np.asarray(cmin, dtype=np.float64).reshape(-1, 3)
        self._cluster_max = np.asarray(cmax, dtype=np.float64).reshape(-1, 3)
        self._cluster_slices = slices

    def scene_bounds_xy(self) -> tuple[float, float, float, float]:
        """Return ``(xmin, xmax, ymin, ymax)`` of static boxes (or default room)."""
        if self.box_min.shape[0] == 0:
            return -5.0, 5.0, -5.0, 5.0
        return (
            float(np.min(self.box_min[:, 0])),
            float(np.max(self.box_max[:, 0])),
            float(np.min(self.box_min[:, 1])),
            float(np.max(self.box_max[:, 1])),
        )

    def cast_single(self, origin: np.ndarray, direction: np.ndarray) -> float:
        """Cast one ray and return distance (``nan`` on miss)."""
        dists, _ = self.cast_batch(
            origin,
            np.asarray(direction, dtype=np.float64).reshape(1, 3),
            ground_z=0.0,
        )
        return float(dists[0])

    def cast_batch(
        self,
        origin: np.ndarray,
        directions: np.ndarray,
        *,
        ground_z: float | None = 0.0,
        chunk_size: int = 2048,
        traffic: Any = None,
        range_max: float = 100.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Vectorized raycast with cluster broad-phase and optional traffic fusion.

        Returns:
            ``(distances, semantic_ids)`` where ``distances`` is ``(N,)`` float64
            (``nan`` for miss) and ``semantic_ids`` is ``(N,)`` uint8
            (``SEMANTIC_SKY | GROUND | WALL | DYNAMIC``).
        """
        dirs = np.asarray(directions, dtype=np.float64).reshape(-1, 3)
        n_rays = dirs.shape[0]
        if n_rays == 0:
            return np.zeros((0,), dtype=np.float64), np.zeros((0,), dtype=np.uint8)
        norms = np.linalg.norm(dirs, axis=1, keepdims=True)
        valid_dir = norms[:, 0] > 1e-12
        dirs = dirs / np.where(norms > 1e-12, norms, 1.0)

        pnt = np.asarray(origin, dtype=np.float64).reshape(3)
        best = np.full((n_rays,), np.inf, dtype=np.float64)
        sem = np.full((n_rays,), SEMANTIC_SKY, dtype=np.uint8)

        n_boxes = self.box_min.shape[0]
        if n_boxes > 0:
            d_min = self.box_min - pnt
            d_max = self.box_max - pnt
            use_clusters = len(self._cluster_slices) > 2
            if use_clusters:
                cd_min = self._cluster_min - pnt
                cd_max = self._cluster_max - pnt
            step = max(64, int(chunk_size))
            for start in range(0, n_rays, step):
                end = min(n_rays, start + step)
                d_chunk = dirs[start:end]
                if not use_clusters:
                    hit_t = _slab_intersect(d_min, d_max, d_chunk)
                    chunk_best = np.min(hit_t, axis=1)
                else:
                    # Broad-phase: test chunk against cluster AABBs using entry t
                    c_hits = _slab_intersect(cd_min, cd_max, d_chunk, entry_only=True)
                    chunk_best = np.full((end - start,), np.inf, dtype=np.float64)
                    # Only inspect clusters that at least one ray in this chunk hits
                    active_clusters = np.where(np.any(np.isfinite(c_hits), axis=0))[0]
                    for cid in active_clusters:
                        ray_mask = c_hits[:, cid] < chunk_best
                        if not np.any(ray_mask):
                            continue
                        s, e = self._cluster_slices[int(cid)]
                        sub_hits = _slab_intersect(
                            d_min[s:e], d_max[s:e], d_chunk[ray_mask]
                        )
                        sub_best = np.min(sub_hits, axis=1)
                        chunk_best[ray_mask] = np.minimum(
                            chunk_best[ray_mask], sub_best
                        )
                wall_hit = np.isfinite(chunk_best)
                best[start:end] = chunk_best
                sem[start:end][wall_hit] = SEMANTIC_WALL

        if ground_z is not None:
            dz = dirs[:, 2]
            valid_g = np.abs(dz) > 1e-9
            tg = np.full((n_rays,), np.inf, dtype=np.float64)
            tg[valid_g] = (float(ground_z) - float(pnt[2])) / dz[valid_g]
            better_g = (tg > 1e-4) & (tg < best)
            best[better_g] = tg[better_g]
            sem[better_g] = SEMANTIC_GROUND

        if traffic is not None and hasattr(traffic, "nearest_batch"):
            dynamic = traffic.nearest_batch(pnt, dirs, float(range_max))
            better_d = np.isfinite(dynamic) & (dynamic > 1e-4) & (dynamic < best)
            best[better_d] = dynamic[better_d]
            sem[better_d] = SEMANTIC_DYNAMIC

        best[~valid_dir] = np.nan
        sem[~valid_dir] = SEMANTIC_SKY
        miss = ~np.isfinite(best)
        best[miss] = np.nan
        sem[miss] = SEMANTIC_SKY
        return best, sem

    def _pinhole_local_dirs(
        self, width: int, height: int, hfov_deg: float, vfov_deg: float, stride: int
    ) -> tuple[np.ndarray, int, int]:
        """Cached camera-frame unit directions ``(sv*su, 3)`` (+X forward, +Y left, +Z up)."""
        key = (
            int(width),
            int(height),
            round(float(hfov_deg), 4),
            round(float(vfov_deg), 4),
            max(1, int(stride)),
        )
        cached = self._pinhole_cache.get(key)
        vs = np.arange(0, key[1], key[4], dtype=np.float64)
        us = np.arange(0, key[0], key[4], dtype=np.float64)
        sv, su = vs.size, us.size
        if cached is not None:
            return cached, sv, su

        fx = 0.5 * key[0] / math.tan(0.5 * math.radians(max(1.0, min(key[2], 175.0))))
        fy = 0.5 * key[1] / math.tan(0.5 * math.radians(max(1.0, min(key[3], 175.0))))
        cx = 0.5 * key[0]
        cy = 0.5 * key[1]
        uu, vv = np.meshgrid(us, vs, indexing="xy")
        opt_x = (uu + 0.5 - cx) / fx
        opt_y = (vv + 0.5 - cy) / fy
        opt_z = np.ones_like(opt_x)
        inv_len = 1.0 / np.maximum(
            np.sqrt(opt_x * opt_x + opt_y * opt_y + opt_z * opt_z), 1e-12
        )
        # Camera frame: +X forward (opt_z), +Y left (-opt_x), +Z up (-opt_y)
        local = np.stack(
            (opt_z * inv_len, -opt_x * inv_len, -opt_y * inv_len), axis=-1
        ).reshape(-1, 3)
        self._pinhole_cache[key] = local
        return local, sv, su

    def _equirect_local_dirs(self, width: int, height: int) -> np.ndarray:
        """Cached 360°×180° equirectangular local unit directions."""
        key = (int(width), int(height))
        cached = self._equirect_cache.get(key)
        if cached is not None:
            return cached
        # Center column = forward (+X), image-left = robot-left (+Y), top = +Z
        u = (np.arange(key[0], dtype=np.float64) + 0.5) / key[0]
        v = (np.arange(key[1], dtype=np.float64) + 0.5) / key[1]
        az = (0.5 - u) * (2.0 * math.pi)
        el = (0.5 - v) * math.pi
        az_g, el_g = np.meshgrid(az, el, indexing="xy")
        ce = np.cos(el_g)
        local = np.stack(
            (ce * np.cos(az_g), ce * np.sin(az_g), np.sin(el_g)), axis=-1
        ).reshape(-1, 3)
        self._equirect_cache[key] = local
        return local

    @staticmethod
    def _rotation_matrix(yaw: float, pitch: float = 0.0) -> np.ndarray:
        """World-from-camera 3x3 rotation for REP-103 ``yaw`` (+Z) and ``pitch`` (+Y)."""
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        # R = Rz(yaw) @ Ry(pitch)
        return np.array(
            [
                [cy * cp, -sy, cy * sp],
                [sy * cp, cy, sy * sp],
                [-sp, 0.0, cp],
            ],
            dtype=np.float64,
        )

    @staticmethod
    def _shade_rgb(
        hits: np.ndarray,
        sem: np.ndarray,
        valid: np.ndarray,
        range_max: float,
    ) -> np.ndarray:
        """Convert distances and semantic IDs into a clean depth-shaded RGB buffer."""
        n = hits.shape[0]
        rgb = np.empty((n, 3), dtype=np.uint8)
        rgb[:, 0] = 48
        rgb[:, 1] = 86
        rgb[:, 2] = 126
        shade = np.clip(
            1.0 - np.nan_to_num(hits, nan=range_max) / max(range_max, 1.0), 0.18, 1.0
        )
        wall = valid & (sem == SEMANTIC_WALL)
        ground = valid & (sem == SEMANTIC_GROUND)
        dyn = valid & (sem == SEMANTIC_DYNAMIC)
        if np.any(wall):
            s = shade[wall]
            rgb[wall, 0] = np.clip(s * 185.0, 30, 220).astype(np.uint8)
            rgb[wall, 1] = np.clip(s * 190.0, 30, 220).astype(np.uint8)
            rgb[wall, 2] = np.clip(s * 200.0, 35, 230).astype(np.uint8)
        if np.any(ground):
            s = shade[ground]
            rgb[ground, 0] = np.clip(s * 110.0, 25, 140).astype(np.uint8)
            rgb[ground, 1] = np.clip(s * 115.0, 25, 145).astype(np.uint8)
            rgb[ground, 2] = np.clip(s * 120.0, 28, 150).astype(np.uint8)
        if np.any(dyn):
            s = shade[dyn]
            rgb[dyn, 0] = np.clip(s * 235.0, 80, 245).astype(np.uint8)
            rgb[dyn, 1] = np.clip(s * 125.0, 40, 150).astype(np.uint8)
            rgb[dyn, 2] = np.clip(s * 55.0, 20, 80).astype(np.uint8)
        return rgb

    def render_pinhole(
        self,
        origin: np.ndarray,
        yaw: float,
        *,
        pitch: float = 0.0,
        width: int,
        height: int,
        hfov_deg: float,
        vfov_deg: float | None = None,
        stride: int = 1,
        range_min: float = 0.1,
        range_max: float = 30.0,
        traffic: Any = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Render ``(rgb, depth, semantic)`` from a pinhole camera."""
        if vfov_deg is None:
            half_h = math.radians(max(1.0, min(float(hfov_deg), 175.0))) * 0.5
            vfov_deg = math.degrees(
                2.0 * math.atan(math.tan(half_h) * (float(height) / max(float(width), 1.0)))
            )
        stride = max(1, int(stride))
        local, sv, su = self._pinhole_local_dirs(
            width, height, float(hfov_deg), float(vfov_deg), stride
        )
        rot = self._rotation_matrix(float(yaw), float(pitch))
        dirs = local @ rot.T
        hits, sem = self.cast_batch(
            origin, dirs, ground_z=0.0, traffic=traffic, range_max=range_max
        )
        valid = np.isfinite(hits) & (hits > float(range_min)) & (hits < float(range_max))
        depth_s = np.where(valid, hits, np.nan).reshape(sv, su).astype(np.float32)
        sem_s = np.where(valid, sem, SEMANTIC_SKY).reshape(sv, su).astype(np.uint32)
        rgb_s = self._shade_rgb(hits, sem, valid, float(range_max)).reshape(sv, su, 3)

        if stride == 1:
            return rgb_s, depth_s, sem_s
        rgb = np.repeat(np.repeat(rgb_s, stride, axis=0), stride, axis=1)[:height, :width]
        depth = np.repeat(np.repeat(depth_s, stride, axis=0), stride, axis=1)[:height, :width]
        semantic = np.repeat(np.repeat(sem_s, stride, axis=0), stride, axis=1)[:height, :width]
        return rgb, depth, semantic

    def render_equirectangular(
        self,
        origin: np.ndarray,
        yaw: float,
        *,
        width: int,
        height: int,
        range_min: float = 0.1,
        range_max: float = 30.0,
        traffic: Any = None,
    ) -> np.ndarray:
        """Render a 360°×180° equirectangular RGB panorama."""
        local = self._equirect_local_dirs(width, height)
        rot = self._rotation_matrix(float(yaw), 0.0)
        dirs = local @ rot.T
        hits, sem = self.cast_batch(
            origin, dirs, ground_z=0.0, traffic=traffic, range_max=range_max
        )
        valid = np.isfinite(hits) & (hits > float(range_min)) & (hits < float(range_max))
        return self._shade_rgb(hits, sem, valid, float(range_max)).reshape(
            int(height), int(width), 3
        )

    def render_topdown_ortho(
        self,
        center_x: float,
        center_y: float,
        span_x: float,
        span_y: float,
        *,
        width: int,
        height: int,
        robot_pose: tuple[float, float, float] | None = None,
        traffic: Any = None,
    ) -> np.ndarray:
        """Fast 2D orthographic top-down RGB rasterization of walls, traffic, and robot."""
        w, h = max(1, int(width)), max(1, int(height))
        sx = max(1e-3, float(span_x))
        sy = max(1e-3, float(span_y))
        img = np.empty((h, w, 3), dtype=np.uint8)
        img[:, :, 0] = 52
        img[:, :, 1] = 56
        img[:, :, 2] = 62

        xmin = center_x - 0.5 * sx
        ymax = center_y + 0.5 * sy

        def _xy_to_px(x0: float, x1: float, y0: float, y1: float) -> tuple[int, int, int, int]:
            c0 = max(0, int(math.floor((x0 - xmin) / sx * w)))
            c1 = min(w, int(math.ceil((x1 - xmin) / sx * w)))
            r0 = max(0, int(math.floor((ymax - y1) / sy * h)))
            r1 = min(h, int(math.ceil((ymax - y0) / sy * h)))
            return r0, r1, c0, c1

        for cx, cy, cz, hx, hy, hz in self.boxes:
            del cz, hz
            r0, r1, c0, c1 = _xy_to_px(cx - hx, cx + hx, cy - hy, cy + hy)
            if r1 > r0 and c1 > c0:
                img[r0:r1, c0:c1] = (175, 180, 190)

        if traffic is not None:
            for body in getattr(traffic, "bodies", ()) or ():
                bx = float(getattr(body, "x", 0.0))
                by = float(getattr(body, "y", 0.0))
                br = float(getattr(body, "radius", 0.3))
                r0, r1, c0, c1 = _xy_to_px(bx - br, bx + br, by - br, by + br)
                if r1 > r0 and c1 > c0:
                    img[r0:r1, c0:c1] = (230, 120, 45)

        if robot_pose is not None:
            rx, ry, _ = robot_pose
            rr = max(0.18, 0.015 * max(sx, sy))
            r0, r1, c0, c1 = _xy_to_px(rx - rr, rx + rr, ry - rr, ry + rr)
            if r1 > r0 and c1 > c0:
                img[r0:r1, c0:c1] = (40, 150, 235)
        return img
