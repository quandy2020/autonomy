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

"""Lightweight URDF path resolve and sensor-mount extraction."""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Mapping, Optional, Tuple


class UrdfModel:
    """Resolved URDF path plus link mounts in base frame (z-up)."""

    SENSOR_LINKS = (
        "laser_link",
        "base_scan",
        "mid360_link",
        "radar",
        "imu_link",
        "imu_in_torso",
        "imu_in_pelvis",
        "imu",
        "camera_link",
        "d435_link",
        "front_camera",
    )

    def __init__(
        self,
        path: Path,
        mounts: Mapping[str, Tuple[float, float, float]],
        parents: Mapping[str, Tuple[str, Tuple[float, float, float]]],
        root: str,
        footprint: Optional[Tuple[Tuple[float, float, float], ...]] = None,
        joint_yaw: Optional[Mapping[str, float]] = None,
        joint_rpy: Optional[Mapping[str, Tuple[float, float, float]]] = None,
        joint_axis: Optional[Mapping[str, Tuple[float, float, float]]] = None,
        joint_name: Optional[Mapping[str, str]] = None,
    ) -> None:
        """Store path and mounts.

        Args:
            path: Absolute URDF file path.
            mounts: Link name → ``(x, y, z)`` meters in root frame (z-up).
            joint_rpy: Child link → joint ``(roll, pitch, yaw)`` radians.
            joint_yaw: Child link → yaw only (kept for planar helpers).
            joint_axis: Child link → revolute/continuous axis unit vector.
            joint_name: Child link → URDF ``<joint name>``.
        """
        self.path = path
        self.mounts = dict(mounts)
        self.parents = dict(parents)
        self.joint_rpy = dict(joint_rpy or {})
        if joint_yaw is not None:
            self.joint_yaw = dict(joint_yaw)
        else:
            self.joint_yaw = {name: float(rpy[2]) for name, rpy in self.joint_rpy.items()}
        self.joint_axis = dict(joint_axis or {})
        self.joint_name = dict(joint_name or {})
        self.root = root
        self.footprint = tuple(footprint or ())

    @staticmethod
    def package_root() -> Path:
        """autosim project root (parent of the Python package)."""
        from autosim.runtime.paths import project_root

        return project_root()

    @classmethod
    def resolve(cls, urdf: str) -> Optional[Path]:
        """Resolve config path; empty string → ``None``.

        Relative paths are under the autosim project root.

        Args:
            urdf: Absolute or project-relative path.

        Returns:
            Absolute path, or ``None`` if blank.
        """
        text = str(urdf or "").strip()
        if not text:
            return None
        path = Path(text)
        if not path.is_absolute():
            path = cls.package_root() / path
        return path.resolve()

    @classmethod
    def load(cls, urdf: str) -> Optional["UrdfModel"]:
        """Load URDF and accumulate mounts for known sensor links.

        Args:
            urdf: Config path (may be empty).

        Returns:
            Model, or ``None`` when ``urdf`` is empty.

        Raises:
            FileNotFoundError: Path set but missing.
            ValueError: Malformed XML or no joints.
        """
        path = cls.resolve(urdf)
        if path is None:
            return None
        if not path.is_file():
            raise FileNotFoundError(f"urdf not found: {path}")
        tree = ET.parse(path)
        parents, joint_rpy, joint_axis, joint_name = cls.joint_parents(tree.getroot())
        if not parents:
            raise ValueError(f"urdf has no joints: {path}")
        root = cls.root_link(parents)
        mounts: Dict[str, Tuple[float, float, float]] = {}
        for link in cls.SENSOR_LINKS:
            if link in parents or link == root:
                mounts[link] = cls.link_xyz(link, parents, root)
        body = "base_link" if ("base_link" in parents or root == "base_link") else root
        footprint = cls.link_footprint(tree.getroot(), body, parents, root)
        return cls(
            path=path,
            mounts=mounts,
            parents=parents,
            root=root,
            footprint=footprint,
            joint_rpy=joint_rpy,
            joint_axis=joint_axis,
            joint_name=joint_name,
        )

    @staticmethod
    def joint_parents(
        root: ET.Element,
    ) -> Tuple[
        Dict[str, Tuple[str, Tuple[float, float, float]]],
        Dict[str, Tuple[float, float, float]],
        Dict[str, Tuple[float, float, float]],
        Dict[str, str],
    ]:
        """Map child link → parent/xyz, RPY, axis, and joint name.

        Args:
            root: ``<robot>`` element.

        Returns:
            ``(parents, joint_rpy, joint_axis, joint_name)``.
        """
        parents: Dict[str, Tuple[str, Tuple[float, float, float]]] = {}
        joint_rpy: Dict[str, Tuple[float, float, float]] = {}
        joint_axis: Dict[str, Tuple[float, float, float]] = {}
        joint_name: Dict[str, str] = {}
        for joint in root.findall("joint"):
            parent_el = joint.find("parent")
            child_el = joint.find("child")
            if parent_el is None or child_el is None:
                continue
            parent = parent_el.get("link")
            child = child_el.get("link")
            if not parent or not child:
                continue
            origin = joint.find("origin")
            parents[child] = (parent, UrdfModel.origin_xyz(origin))
            joint_rpy[child] = UrdfModel.origin_rpy(origin)
            joint_axis[child] = UrdfModel.origin_axis(joint.find("axis"))
            joint_name[child] = str(joint.get("name") or child)
        return parents, joint_rpy, joint_axis, joint_name

    @staticmethod
    def origin_axis(axis: Optional[ET.Element]) -> Tuple[float, float, float]:
        """Parse ``<axis xyz>`` (default ``+Z``)."""
        if axis is None:
            return (0.0, 0.0, 1.0)
        parts = str(axis.get("xyz", "0 0 1")).split()
        if len(parts) != 3:
            return (0.0, 0.0, 1.0)
        return (float(parts[0]), float(parts[1]), float(parts[2]))

    @staticmethod
    def origin_xyz(origin: Optional[ET.Element]) -> Tuple[float, float, float]:
        """Parse ``xyz`` from an ``<origin>`` element."""
        if origin is None:
            return (0.0, 0.0, 0.0)
        parts = str(origin.get("xyz", "0 0 0")).split()
        if len(parts) != 3:
            return (0.0, 0.0, 0.0)
        return (float(parts[0]), float(parts[1]), float(parts[2]))

    @staticmethod
    def origin_rpy(origin: Optional[ET.Element]) -> Tuple[float, float, float]:
        """Parse ``rpy`` from an ``<origin>`` (URDF fixed-axis roll/pitch/yaw)."""
        if origin is None:
            return (0.0, 0.0, 0.0)
        parts = str(origin.get("rpy", "0 0 0")).split()
        if len(parts) != 3:
            return (0.0, 0.0, 0.0)
        return (float(parts[0]), float(parts[1]), float(parts[2]))

    @staticmethod
    def origin_yaw(origin: Optional[ET.Element]) -> float:
        """Yaw (radians) from an ``<origin rpy="roll pitch yaw">`` element."""
        return UrdfModel.origin_rpy(origin)[2]

    @staticmethod
    def link_footprint(
        robot_root: ET.Element,
        body_link: str,
        parents: Mapping[str, Tuple[str, Tuple[float, float, float]]],
        root: str,
    ) -> Tuple[Tuple[float, float, float], ...]:
        """Project a box body link onto the ground plane as a rectangle polygon."""
        body_node = None
        for link in robot_root.findall("link"):
            if link.get("name") == body_link:
                body_node = link
                break
        if body_node is None:
            return ()

        geometry_parent = body_node.find("collision")
        if geometry_parent is None:
            geometry_parent = body_node.find("visual")
        if geometry_parent is None:
            return ()

        geometry = geometry_parent.find("geometry")
        if geometry is None:
            return ()
        box = geometry.find("box")
        if box is None:
            return ()
        size_attr = str(box.get("size", "")).split()
        if len(size_attr) != 3:
            return ()
        try:
            size_x = float(size_attr[0])
            size_y = float(size_attr[1])
        except ValueError:
            return ()

        origin_x, origin_y, _ = UrdfModel.origin_xyz(geometry_parent.find("origin"))
        base_x = base_y = 0.0
        if body_link != root:
            try:
                base_x, base_y, _ = UrdfModel.link_xyz(body_link, parents, root)
            except ValueError:
                return ()
        cx = base_x + origin_x
        cy = base_y + origin_y
        hx = size_x * 0.5
        hy = size_y * 0.5
        return (
            (cx + hx, cy + hy, 0.0),
            (cx + hx, cy - hy, 0.0),
            (cx - hx, cy - hy, 0.0),
            (cx - hx, cy + hy, 0.0),
        )

    @staticmethod
    def root_link(parents: Mapping[str, Tuple[str, Tuple[float, float, float]]]) -> str:
        """Pick ``base_footprint``, else ``base_link``, else first parent without parent."""
        children = set(parents)
        candidates = {parent for parent, _ in parents.values()} - children
        if "base_footprint" in candidates:
            return "base_footprint"
        if "base_link" in candidates:
            return "base_link"
        if candidates:
            return sorted(candidates)[0]
        raise ValueError("urdf has no root link")

    @staticmethod
    def link_xyz(
        link: str,
        parents: Mapping[str, Tuple[str, Tuple[float, float, float]]],
        root: str,
    ) -> Tuple[float, float, float]:
        """Accumulate translations from ``root`` to ``link`` (ignore rpy)."""
        x = y = z = 0.0
        current = link
        for _ in range(len(parents) + 1):
            if current == root:
                return (x, y, z)
            if current not in parents:
                raise ValueError(f"link {link!r} not connected to root {root!r}")
            parent, (dx, dy, dz) = parents[current]
            x += dx
            y += dy
            z += dz
            current = parent
        raise ValueError(f"cycle while resolving link {link!r}")

    def link_xyz_from(self, parent: str, child: str) -> Tuple[float, float, float]:
        """Accumulate translation from ``parent`` to descendant ``child``."""
        if parent == child:
            return (0.0, 0.0, 0.0)
        x = y = z = 0.0
        current = child
        for _ in range(len(self.parents) + 1):
            if current == parent:
                return (x, y, z)
            if current not in self.parents:
                raise ValueError(f"link {child!r} not connected to parent {parent!r}")
            next_parent, (dx, dy, dz) = self.parents[current]
            x += dx
            y += dy
            z += dz
            current = next_parent
        raise ValueError(f"cycle while resolving link {child!r}")

    def link_yaw_from(self, parent: str, child: str) -> float:
        """Sum joint yaw from ``parent`` down to ``child`` (radians, about +Z)."""
        import math

        if parent == child:
            return 0.0
        yaw = 0.0
        current = child
        for _ in range(len(self.parents) + 1):
            if current == parent:
                return math.atan2(math.sin(yaw), math.cos(yaw))
            if current not in self.parents:
                raise ValueError(f"link {child!r} not connected to parent {parent!r}")
            yaw += float(self.joint_yaw.get(current, 0.0))
            current = self.parents[current][0]
        raise ValueError(f"cycle while resolving link {child!r}")

    def link_pose(self, link: str, body: str | None = None) -> Tuple[float, float, float, float]:
        """``link`` origin in ``body`` (default ``base_link``): x, y, z, yaw."""
        frame = body or self.body_frame()
        x, y, z = self.link_xyz_from(frame, link)
        return (x, y, z, self.link_yaw_from(frame, link))

    def odom_child_frame(self, fallback: str = "base_link") -> str:
        """Preferred dynamic child frame for ``odom``."""
        return self.root or fallback

    def body_frame(self) -> str:
        """Preferred robot body frame for sensor mounts."""
        if "base_link" in self.parents or self.root == "base_link":
            return "base_link"
        return self.root

    def laser_xyz(self) -> Tuple[float, float, float]:
        """Preferred lidar mount in root coordinates."""
        for name in ("laser_link", "base_scan", "mid360_link", "radar"):
            if name in self.mounts:
                return self.mounts[name]
        return (0.0, 0.0, 0.0)

    def imu_xyz(self) -> Tuple[float, float, float]:
        """IMU mount or origin."""
        for name in ("imu_link", "imu_in_torso", "imu_in_pelvis", "imu"):
            if name in self.mounts:
                return self.mounts[name]
        return (0.0, 0.0, 0.0)

    def camera_xyz(self) -> Tuple[float, float, float]:
        """Camera mount or origin."""
        for name in ("camera_link", "d435_link", "front_camera"):
            if name in self.mounts:
                return self.mounts[name]
        return (0.0, 0.0, 0.0)

    def link_transform(self, link: str, positions: Mapping[str, float] | None = None):
        """Full URDF root-to-link transform, including moving joint angles."""
        import numpy as np
        from autosim.robot.joints import load_joints, joint_transform

        joints = getattr(self, "scalar_joints", None)
        if joints is None:
            joints = load_joints(self.path)
            self.scalar_joints = joints
        state = positions or {}
        chain = []
        current = link
        for _ in range(len(self.parents) + 1):
            if current == self.root:
                break
            if current not in self.parents:
                raise ValueError(f"unknown or disconnected URDF link: {link}")
            chain.append(current)
            current = self.parents[current][0]
        else:
            raise ValueError(f"URDF cycle at {link}")
        result = np.eye(4)
        for child in reversed(chain):
            name = self.joint_name[child]
            joint = joints.get(name)
            xyz, quaternion = joint_transform(
                self.parents[child][1], self.joint_rpy[child],
                self.joint_axis[child] if joint else (1, 0, 0),
                joint.kind if joint else "fixed", state.get(name, 0.0),
            )
            x, y, z, w = quaternion
            rotation = np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
            ])
            step = np.eye(4)
            step[:3, :3], step[:3, 3] = rotation, xyz
            result = result @ step
        return result

    def footprint_polygon(self) -> Tuple[Tuple[float, float, float], ...]:
        """Ground-plane footprint polygon derived from the URDF when available."""
        return self.footprint


def _bolza_asset_roots() -> list[Path]:
    """Bolza / OCS2 mesh roots (env, then in-tree examples/assets)."""
    roots: list[Path] = []
    for key in (
        "BOLZA_ROBOTIC_ASSETS",
        "AUTOMANIP_ROBOTIC_ASSETS",
        "OCS2_ROBOTIC_ASSETS",
    ):
        value = os.environ.get(key, "").strip()
        if value:
            roots.append(Path(value))
    roots.append(
        UrdfModel.package_root() / ".." / "automanip/bolza/examples/assets"
    )
    return roots


def resolve_mesh_path(urdf_path: Path, filename: str) -> Path:
    """Resolve one URDF ``<mesh filename>`` against the URDF location.

    Args:
        urdf_path: Absolute URDF path.
        filename: Raw ``filename`` attribute.

    Returns:
        Absolute candidate path (existence is not checked).
    """
    raw = str(filename or "").strip()
    if raw.startswith("file://"):
        raw = raw[len("file://") :]
    if raw.startswith("package://"):
        # ``package://<pkg>/<rest>``: the shipped packages keep meshes under
        # the autosim project root, so drop the package name.
        parts = raw[len("package://") :].split("/", 1)
        rest = parts[1] if len(parts) > 1 else ""
        primary = (UrdfModel.package_root() / rest).resolve()
        if primary.is_file():
            return primary
        rel = rest[len("resources/") :] if rest.startswith("resources/") else rest
        for root in _bolza_asset_roots():
            candidate = (root / rel).resolve()
            if candidate.is_file():
                return candidate
        return primary
    path = Path(raw).expanduser()
    if path.is_absolute():
        return path
    return (Path(urdf_path).parent / path).resolve()


def mesh_references(urdf_path: Path) -> list[Tuple[str, Path]]:
    """Return ``(raw filename, resolved path)`` for every URDF mesh.

    Args:
        urdf_path: Absolute URDF path.

    Returns:
        One entry per ``<mesh>`` element, in document order.

    Raises:
        OSError: URDF unreadable.
        ValueError: Malformed XML.
    """
    root = ET.parse(Path(urdf_path)).getroot()
    found: list[Tuple[str, Path]] = []
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename")
        if not filename:
            continue
        found.append((filename, resolve_mesh_path(Path(urdf_path), filename)))
    return found


def missing_meshes(urdf_path: Path) -> list[str]:
    """Return raw mesh filenames whose files do not exist.

    A missing mesh is the failure mode behind partially rendered robots: the
    URDF still loads, but the link draws as an empty node.

    Args:
        urdf_path: Absolute URDF path.

    Returns:
        Sorted, de-duplicated raw filenames.
    """
    missing = {
        raw for raw, path in mesh_references(urdf_path) if not path.is_file()
    }
    return sorted(missing)
