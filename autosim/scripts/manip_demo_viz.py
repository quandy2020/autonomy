# Copyright 2026 The Openbot Authors (duyongquan)
"""MoveIt-style overlays for the Panda plant: query ghosts, trail, wall, gripper."""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

from automsgs.msgs.geometry_msgs.pose_array_pb2 import PoseArray
from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
from automsgs.msgs.geometry_msgs.transform_stamped_pb2 import TransformStamped
from automsgs.msgs.nav_msgs.path_pb2 import Path as NavPath
from automsgs.msgs.sensor_msgs.camera_info_pb2 import CameraInfo
from automsgs.msgs.sensor_msgs.image_pb2 import Image
from automsgs.msgs.sensor_msgs.joint_state_pb2 import JointState
from automsgs.msgs.tf2_msgs.tf_message_pb2 import TFMessage
from automsgs.msgs.trajectory_msgs.joint_trajectory_pb2 import JointTrajectory
from automsgs.msgs.trajectory_msgs.joint_trajectory_point_pb2 import JointTrajectoryPoint
from automsgs.msgs.vision_msgs.detection2d_array_pb2 import Detection2DArray
from automsgs.msgs.visualization_msgs.bounding_box_pb2 import BoundingBox
from automsgs.msgs.visualization_msgs.bounding_box_array_pb2 import BoundingBoxArray
from automsgs.msgs.visualization_msgs.marker_array_pb2 import MarkerArray
from automsgs.msgs.visualization_msgs.marker_pb2 import Marker

FRAME = "panda_link0"
ARM = [
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7",
]
FINGERS = ["panda_finger_joint1", "panda_finger_joint2"]
POSES = {
    "home": (0.0, 0.0, 0.0, -1.5708, 0.0, 1.5708, 0.7854),
    "ready": (0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785),
    # High, in front of both furniture — PTP via here keeps a carried object
    # off the table/cabinet instead of sweeping through them.
    "clear": (0.0, -1.064, 0.0, -2.236, 0.0, 1.568, 0.785),
    "grasp": (0.7, -0.4, 0.1, -2.1, 0.0, 1.85, 0.785),
    "place": (-0.55, -0.35, -0.1, -2.05, 0.0, 1.8, 0.785),
    # Wrist RGB-D +X (camera_link) must hit the furniture cluster.
    "look_cabinet": (-1.337, -1.427, 0.404, -2.956, 1.967, 1.563, -1.033),
    "look_table": (-0.479, -1.536, 0.472, -2.471, -1.405, 0.322, 2.254),
}
LABEL_ID = {
    "bottle": 39,
    "cup": 41,
    "apple": 47,
    "book": 73,
    "banana": 46,
    "vase": 75,
}
CLASS_DEPTH = {
    "bottle": 0.06,
    "cup": 0.07,
    "apple": 0.07,
    "book": 0.04,
    "banana": 0.04,
    "vase": 0.07,
}
# Full 3D extents (m) along camera_link X/Y/Z when the 2D box is thin.
CLASS_BOX = {
    "bottle": (0.07, 0.07, 0.18),
    "cup": (0.08, 0.08, 0.09),
    "apple": (0.08, 0.08, 0.08),
    "book": (0.05, 0.16, 0.12),
    "banana": (0.05, 0.04, 0.14),
    "vase": (0.08, 0.08, 0.16),
}
CLASS_COLOR = {
    "bottle": (0.10, 0.62, 0.28),
    "cup": (0.15, 0.72, 0.92),
    "apple": (0.90, 0.12, 0.10),
    "book": (0.18, 0.40, 0.88),
    "banana": (0.96, 0.82, 0.10),
    "vase": (0.78, 0.22, 0.72),
}
CLASS_LABEL = {
    "bottle": 1,
    "cup": 2,
    "apple": 3,
    "book": 4,
    "banana": 5,
    "vase": 6,
}
# Drop YOLO floor FPs (airplane, etc.) and boxes that sit on the grid.
DET_MIN_SCORE = 0.45
DET_MIN_Z = 0.32
DET_MAX_EDGE = 0.28
# World (panda_link0) slots. Cabinet +X, table −X.
# Front/top vs back/lower so a shuttle never stacks two bodies on the same XY.
OBJECTS = {
    "bottle": {
        "cabinet": (0.68, 0.12, 0.644),
        "table": (-0.56, 0.10, 0.530),
    },
    "apple": {
        "cabinet": (0.68, -0.12, 0.600),
        "table": (-0.74, 0.04, 0.470),
    },
    "cup": {
        "cabinet": (0.68, 0.00, 0.606),
        "table": (-0.62, -0.12, 0.480),
    },
    "book": {
        "cabinet": (0.84, 0.12, 0.380),
        "table": (-0.56, 0.10, 0.456),
    },
    "banana": {
        "cabinet": (0.84, -0.12, 0.360),
        "table": (-0.74, 0.04, 0.458),
    },
    "vase": {
        "cabinet": (0.84, 0.00, 0.420),
        "table": (-0.62, -0.12, 0.512),
    },
}
CABINET_ITEMS = ("bottle", "apple", "cup")
TABLE_ITEMS = ("book", "banana", "vase")
# Cabinet: TCP approaches through the −X opening. Table: top-down −Z.
# Joints checked against cabinet/table AABBs (no through-panel IK).
GRASP = {
    "bottle": {
        "cabinet": (-0.4786, -0.1617, 0.6270, -1.8657, -2.7792, 2.6761, -2.8973),
        "table": (2.4588, 0.0569, 0.5262, -1.4832, -0.0376, 1.5359, 2.2194),
    },
    "apple": {
        "cabinet": (1.2668, -0.5467, -1.2514, -1.9028, -1.5376, 2.7305, -2.8973),
        "table": (2.8973, 0.1898, 0.1731, -1.8415, -0.2368, 2.9293, -0.6530),
    },
    "cup": {
        "cabinet": (1.4729, -0.6727, -1.2347, -1.9274, -1.6888, 2.7436, -2.8973),
        "table": (2.7049, 0.2887, 0.7586, -1.3774, -0.2057, 1.5881, 2.6806),
    },
    "book": {
        "cabinet": (0.0215, 0.6450, -0.0045, -1.1810, 0.8778, 2.1330, 1.3378),
        "table": (2.4589, 0.0156, 0.5091, -1.7096, -0.0175, 1.7266, 2.2082),
    },
    "banana": {
        "cabinet": (2.1850, -0.8413, -2.0393, -1.5937, -2.4846, 2.4174, -2.6568),
        "table": (2.8973, 0.1996, 0.1718, -1.8564, -0.2387, 2.9487, -0.6504),
    },
    "vase": {
        "cabinet": (2.2427, -0.8118, -1.9302, -1.5421, -1.9700, 2.5790, -2.8973),
        "table": (2.7288, 0.3196, 0.7670, -1.2597, -0.2286, 1.4947, 2.6872),
    },
}
PREGRASP = {
    "bottle": {
        "cabinet": (0.0389, -0.5750, 0.0656, -2.1837, -1.2095, 3.0145, -2.8410),
        "table": (2.5477, 0.2577, 0.5622, -0.9564, -0.1463, 1.1846, 2.2572),
    },
    "apple": {
        "cabinet": (0.8225, -0.9460, -0.7284, -2.2247, -1.4034, 2.5335, -2.8973),
        "table": (2.8973, 0.1325, 0.1803, -1.7570, -0.2363, 2.9597, -0.6538),
    },
    "cup": {
        "cabinet": (1.0315, -0.9840, -0.7335, -2.2755, -1.4686, 2.6289, -2.8973),
        "table": (2.8973, 0.4809, 0.7490, -0.8311, -0.3415, 1.2215, 2.6899),
    },
    "book": {
        "cabinet": (-0.0262, 0.3157, -0.0139, -1.4335, 0.8027, 1.6760, 1.3327),
        "table": (2.4753, 0.0826, 0.5220, -1.3865, -0.0419, 1.4615, 2.2089),
    },
    "banana": {
        "cabinet": (1.4887, -0.6356, -1.5555, -2.0244, -2.6952, 2.7497, -2.7740),
        "table": (2.8973, 0.1372, 0.1790, -1.7772, -0.2379, 2.9770, -0.6508),
    },
    "vase": {
        "cabinet": (1.5384, -0.6313, -1.3459, -2.0254, -1.5344, 2.5923, -2.8973),
        "table": (2.7986, 0.5564, 1.0411, -0.8102, -0.5219, 1.1734, 2.7536),
    },
}
# Planning-scene boxes (center + full extents, panda_link0). Opening is free.
FURNITURE = (
    ("cab_left", 0.74, 0.228, 0.40, 0.32, 0.024, 0.80),
    ("cab_right", 0.74, -0.228, 0.40, 0.32, 0.024, 0.80),
    ("cab_back", 0.890, 0.0, 0.40, 0.020, 0.432, 0.80),
    ("cab_bottom", 0.74, 0.0, 0.014, 0.31, 0.432, 0.028),
    ("cab_top", 0.74, 0.0, 0.800, 0.336, 0.472, 0.024),
    ("table_top", -0.64, 0.0, 0.422, 0.60, 0.48, 0.036),
)
OPEN = 0.04
CLOSED = 0.0
TCP_LINK = "panda_hand_tcp"
URDF_PATH = Path(__file__).resolve().parents[1] / "robot/panda/panda.urdf"
GRIP_DURATION = 0.35


def _stamp(header: Any, now: float, frame: str = FRAME) -> None:
    header.stamp.sec = int(now)
    header.stamp.nanosec = int((now % 1.0) * 1e9)
    header.frame_id = frame


def _load_panda_urdf() -> Any:
    root = str(Path(__file__).resolve().parents[1])
    if root not in sys.path:
        sys.path.insert(0, root)
    try:
        from autosim.robot.urdf import UrdfModel

        return UrdfModel.load(str(URDF_PATH))
    except Exception:
        return None


def _quat_from_R(rot: np.ndarray) -> tuple[float, float, float, float]:
    m = np.asarray(rot, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(m))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return (
            (m[2, 1] - m[1, 2]) / scale,
            (m[0, 2] - m[2, 0]) / scale,
            (m[1, 0] - m[0, 1]) / scale,
            0.25 * scale,
        )
    if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        scale = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        return (
            0.25 * scale,
            (m[0, 1] + m[1, 0]) / scale,
            (m[0, 2] + m[2, 0]) / scale,
            (m[2, 1] - m[1, 2]) / scale,
        )
    if m[1, 1] > m[2, 2]:
        scale = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        return (
            (m[0, 1] + m[1, 0]) / scale,
            0.25 * scale,
            (m[1, 2] + m[2, 1]) / scale,
            (m[0, 2] - m[2, 0]) / scale,
        )
    scale = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
    return (
        (m[0, 2] + m[2, 0]) / scale,
        (m[1, 2] + m[2, 1]) / scale,
        0.25 * scale,
        (m[1, 0] - m[0, 1]) / scale,
    )


def _nav_path(
    now: float,
    xyz: list[tuple[float, float, float]],
    quat: list[tuple[float, float, float, float]],
) -> NavPath:
    path = NavPath()
    _stamp(path.header, now)
    for index, point in enumerate(xyz):
        pose = path.poses.add()
        _stamp(pose.header, now)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = point
        q = quat[index] if index < len(quat) else (0.0, 0.0, 0.0, 1.0)
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
    return path


def _line_strip(
    now: float,
    ns: str,
    ident: int,
    xyz: list[tuple[float, float, float]],
    rgba: tuple[float, float, float, float],
    width: float,
) -> Marker:
    marker = Marker()
    _stamp(marker.header, now)
    marker.ns = ns
    marker.id = ident
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = width
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
    marker.frame_locked = True
    for point in xyz:
        item = marker.points.add()
        item.x, item.y, item.z = point
    return marker


def _gripper_motion_markers(
    now: float,
    planned: list[tuple[float, float, float]],
    executed: list[tuple[float, float, float]],
    tcp: tuple[float, float, float],
    rot: np.ndarray,
    gap: float,
) -> MarkerArray:
    out = MarkerArray()
    gone = _line_strip(now, "arm_traj", 1, [], (0.15, 0.55, 1.0, 0.0), 0.012)
    gone.action = Marker.DELETE
    out.markers.append(gone)
    gone = _line_strip(now, "arm_traj", 2, [], (0.20, 0.95, 0.45, 0.0), 0.010)
    gone.action = Marker.DELETE
    out.markers.append(gone)
    _ = (planned, executed)
    axes = ((1.0, 0.2, 0.2, 1.0), (0.2, 0.9, 0.3, 1.0), (0.25, 0.45, 1.0, 1.0))
    length = 0.12
    origin = np.asarray(tcp, dtype=np.float64)
    for index in range(3):
        axis = Marker()
        _stamp(axis.header, now)
        axis.ns = "gripper"
        axis.id = 10 + index
        axis.type = Marker.ARROW
        axis.action = Marker.ADD
        axis.scale.x = 0.012
        axis.scale.y = 0.022
        axis.scale.z = 0.018
        axis.color.r, axis.color.g, axis.color.b, axis.color.a = axes[index]
        axis.frame_locked = True
        start = axis.points.add()
        start.x, start.y, start.z = (float(origin[0]), float(origin[1]), float(origin[2]))
        end = axis.points.add()
        tip = origin + rot[:, index] * length
        end.x, end.y, end.z = (float(tip[0]), float(tip[1]), float(tip[2]))
        out.markers.append(axis)
    label = Marker()
    _stamp(label.header, now)
    label.ns = "gripper"
    label.id = 20
    label.type = Marker.TEXT_VIEW_FACING
    label.action = Marker.ADD
    label.pose.position.x = tcp[0]
    label.pose.position.y = tcp[1]
    label.pose.position.z = tcp[2] + 0.08
    label.pose.orientation.w = 1.0
    label.scale.z = 0.03
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0
    label.text = f"TCP gap={gap:.3f}m"
    label.frame_locked = True
    out.markers.append(label)
    for sign, ident in ((1.0, 30), (-1.0, 31)):
        finger = Marker()
        _stamp(finger.header, now)
        finger.ns = "gripper"
        finger.id = ident
        finger.type = Marker.CUBE
        finger.action = Marker.ADD
        offset = rot[:, 1] * (0.012 + float(gap)) * sign + rot[:, 2] * -0.02
        finger.pose.position.x = tcp[0] + float(offset[0])
        finger.pose.position.y = tcp[1] + float(offset[1])
        finger.pose.position.z = tcp[2] + float(offset[2])
        qx, qy, qz, qw = _quat_from_R(rot)
        finger.pose.orientation.x = qx
        finger.pose.orientation.y = qy
        finger.pose.orientation.z = qz
        finger.pose.orientation.w = qw
        finger.scale.x, finger.scale.y, finger.scale.z = (0.018, 0.010, 0.045)
        finger.color.r, finger.color.g, finger.color.b, finger.color.a = (0.95, 0.78, 0.18, 1.0)
        finger.frame_locked = True
        out.markers.append(finger)
    return out


def joint_state(arm: tuple[float, ...] | list[float], gap: float, now: float) -> JointState:
    msg = JointState()
    _stamp(msg.header, now)
    msg.name.extend(ARM + FINGERS)
    msg.position.extend(list(arm) + [gap, gap])
    return msg


class ScenePublisher:
    def __init__(self, node: Any) -> None:
        self._lock = threading.Lock()
        self.caption = "Franka Panda + gripper"
        self.objects = {
            name: OBJECTS[name]["cabinet" if name in CABINET_ITEMS else "table"]
            for name in OBJECTS
        }
        self.start_q = POSES["ready"]
        self.goal_q = POSES["ready"]
        self.gap = OPEN
        self._waypoints: list[tuple[float, ...]] = []
        self._trail_q: tuple[float, ...] | None = None
        self._plant_q: tuple[float, ...] = POSES["ready"]
        self._plant_gap = OPEN
        self._attached: str | None = None
        self._carry_offset = np.zeros(3, dtype=np.float64)
        self._planned_xyz: list[tuple[float, float, float]] = []
        self._planned_quat: list[tuple[float, float, float, float]] = []
        self._executed_xyz: list[tuple[float, float, float]] = []
        self._tcp_xyz = (0.3, 0.0, 0.5)
        self._tcp_quat = (0.0, 0.0, 0.0, 1.0)
        self._tcp_R = np.eye(3)
        self._urdf = _load_panda_urdf()
        self._start_w = node.create_writer(
            "/automanip/query_start/joint_states", JointState, qos_depth=2
        )
        self._goal_w = node.create_writer(
            "/automanip/query_goal/joint_states", JointState, qos_depth=2
        )
        self._trail_w = node.create_writer(
            "/automanip/trail/joint_states", JointState, qos_depth=2
        )
        self._markers = node.create_writer(
            "/automanip/scene_markers", MarkerArray, qos_depth=2
        )
        self._motion = node.create_writer(
            "/automanip/motion_markers", MarkerArray, qos_depth=2
        )
        self._grip_w = node.create_writer(
            "/gripper_controller/joint_trajectory", JointTrajectory, qos_depth=2
        )
        self._object_w = node.create_writer(
            "/autosim/object_pose", TransformStamped, qos_depth=12
        )
        self._plan_path_w = node.create_writer(
            "/automanip/planned_path", NavPath, qos_depth=2
        )
        self._exec_path_w = node.create_writer(
            "/automanip/executed_path", NavPath, qos_depth=2
        )
        self._grip_pose_w = node.create_writer(
            "/automanip/gripper_pose", PoseStamped, qos_depth=2
        )
        node.create_reader(
            "/automanip/display_planned_path", self._on_traj, JointTrajectory
        )
        node.create_reader("/joint_states", self._on_joints, JointState)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def set_goal_named(self, name: str) -> None:
        with self._lock:
            self.goal_q = POSES.get(name, self.goal_q)

    def set_start_named(self, name: str) -> None:
        with self._lock:
            self.start_q = POSES.get(name, self.start_q)

    def set_goal_q(self, joints: tuple[float, ...] | list[float]) -> None:
        with self._lock:
            self.goal_q = tuple(float(v) for v in joints)

    def set_start_q(self, joints: tuple[float, ...] | list[float]) -> None:
        with self._lock:
            self.start_q = tuple(float(v) for v in joints)

    def gripper(self, gap: float, duration: float = GRIP_DURATION) -> None:
        self.gap = gap
        traj = JointTrajectory()
        now = time.time()
        _stamp(traj.header, now)
        traj.joint_names.extend(FINGERS)
        end = traj.points.add()
        end.positions.extend([gap, gap])
        end.time_from_start.sec = int(duration)
        end.time_from_start.nanosec = int((duration % 1.0) * 1e9)
        self._grip_w.write(traj)

    def attach(self, name: str) -> None:
        with self._lock:
            self._attached = name
            obj = np.asarray(self.objects[name], dtype=np.float64)
            tcp = np.asarray(self._tcp_xyz, dtype=np.float64)
            rot = np.asarray(self._tcp_R, dtype=np.float64)
            offset = rot.T @ (obj - tcp)
            # Grasp TCP can stand off the slot; clamp so the body stays in the
            # jaws instead of 10 cm along +Z, which becomes "into the table"
            # after the wrist flips for a top-down place.
            length = float(np.linalg.norm(offset))
            if length > 0.04:
                offset = offset * (0.04 / length)
            self._carry_offset = offset

    def detach(self, name: str, xyz: tuple[float, float, float]) -> None:
        with self._lock:
            if self._attached == name:
                self._attached = None
                self._carry_offset = np.zeros(3, dtype=np.float64)
            self.objects[name] = (float(xyz[0]), float(xyz[1]), float(xyz[2]))

    def clear_traj(self) -> None:
        with self._lock:
            self._waypoints = []
            self._trail_q = None
            self._planned_xyz = []
            self._planned_quat = []
            self._executed_xyz = []

    def set_plan_q(
        self,
        start: tuple[float, ...] | list[float],
        goal: tuple[float, ...] | list[float],
        steps: int = 16,
    ) -> None:
        """Replace the displayed plan with a joint-space PTP in panda_link0."""
        begin = np.asarray(start, dtype=np.float64).reshape(-1)[:7]
        end = np.asarray(goal, dtype=np.float64).reshape(-1)[:7]
        count = max(2, int(steps))
        points: list[tuple[float, ...]] = []
        planned_xyz: list[tuple[float, float, float]] = []
        planned_quat: list[tuple[float, float, float, float]] = []
        for index in range(count):
            u = index / float(count - 1)
            q = tuple(((1.0 - u) * begin + u * end).tolist())
            xyz, quat, _ = self._tcp_fk(q, OPEN)
            points.append(q)
            planned_xyz.append(xyz)
            planned_quat.append(quat)
        with self._lock:
            self._waypoints = points
            self._trail_q = None
            self._planned_xyz = planned_xyz
            self._planned_quat = planned_quat
            self._executed_xyz = []

    def plant_q(self) -> tuple[float, ...]:
        with self._lock:
            return self._plant_q

    def _on_traj(self, traj: JointTrajectory) -> None:
        names = list(traj.joint_names)
        points: list[tuple[float, ...]] = []
        for point in traj.points:
            q = []
            for name in ARM:
                if name in names:
                    q.append(point.positions[names.index(name)])
                else:
                    q.append(0.0)
            points.append(tuple(q))
        planned_xyz: list[tuple[float, float, float]] = []
        planned_quat: list[tuple[float, float, float, float]] = []
        for q in points:
            xyz, quat, _ = self._tcp_fk(q, OPEN)
            planned_xyz.append(xyz)
            planned_quat.append(quat)
        with self._lock:
            self._waypoints = points
            self._trail_q = None
            self._planned_xyz = planned_xyz
            self._planned_quat = planned_quat
            self._executed_xyz = []
            self._trail_q = None

    def _on_joints(self, msg: JointState) -> None:
        names = list(msg.name)
        pos = list(msg.position)
        arm: list[float] = []
        for name in ARM:
            arm.append(float(pos[names.index(name)]) if name in names else 0.0)
        gap = self.gap
        if "panda_finger_joint1" in names:
            gap = float(pos[names.index("panda_finger_joint1")])
        xyz, quat, rot = self._tcp_fk(tuple(arm), gap)
        with self._lock:
            self._plant_q = tuple(arm)
            self._plant_gap = gap
            self._tcp_xyz = xyz
            self._tcp_quat = quat
            self._tcp_R = rot
            trail = self._executed_xyz
            if not trail or math.dist(trail[-1], xyz) > 0.008:
                trail.append(xyz)
                if len(trail) > 400:
                    del trail[: len(trail) - 400]
            attached = self._attached
            if attached:
                offset = np.asarray(self._carry_offset, dtype=np.float64)
                carry = np.asarray(xyz, dtype=np.float64) + rot @ offset
                # Keep the upright mocap body off the floor during wrist flips.
                carry[2] = max(float(carry[2]), 0.16)
                self.objects[attached] = (
                    float(carry[0]),
                    float(carry[1]),
                    float(carry[2]),
                )

    def _tcp_fk(
        self, arm: tuple[float, ...] | list[float], gap: float
    ) -> tuple[tuple[float, float, float], tuple[float, float, float, float], np.ndarray]:
        positions = {name: float(arm[index]) for index, name in enumerate(ARM) if index < len(arm)}
        positions["panda_finger_joint1"] = float(gap)
        positions["panda_finger_joint2"] = float(gap)
        if self._urdf is None:
            xyz = self._tcp_xyz
            quat = self._tcp_quat
            return xyz, quat, np.array(self._tcp_R, copy=True)
        matrix = self._urdf.link_transform(TCP_LINK, positions)
        rot = np.asarray(matrix[:3, :3], dtype=np.float64)
        xyz = (float(matrix[0, 3]), float(matrix[1, 3]), float(matrix[2, 3]))
        return xyz, _quat_from_R(rot), rot

    def _loop(self) -> None:
        while not self._stop.wait(0.08):
            self.publish()

    def publish(self) -> None:
        now = time.time()
        with self._lock:
            start_q = self.start_q
            goal_q = self.goal_q
            gap = self.gap
            trail_q = self._trail_q
            caption = self.caption
            objects = dict(self.objects)
            planned_xyz = list(self._planned_xyz)
            planned_quat = list(self._planned_quat)
            executed_xyz = list(self._executed_xyz)
            tcp_xyz = self._tcp_xyz
            tcp_quat = self._tcp_quat
            tcp_R = np.array(self._tcp_R, copy=True)
            plant_gap = self._plant_gap
            plant_q = self._plant_q
        if planned_xyz and math.dist(tcp_xyz, planned_xyz[-1]) < 0.03:
            planned_xyz = []
            planned_quat = []
            with self._lock:
                self._planned_xyz = []
                self._planned_quat = []
        if executed_xyz and all(
            abs(float(left) - float(right)) < 0.03
            for left, right in zip(plant_q, goal_q)
        ):
            executed_xyz = []
            with self._lock:
                self._executed_xyz = []
        self._start_w.write(joint_state(start_q, gap, now))
        self._goal_w.write(joint_state(goal_q, gap, now))
        if trail_q is not None:
            self._trail_w.write(joint_state(trail_q, gap, now))
        self._plan_path_w.write(_nav_path(now, planned_xyz, planned_quat))
        exec_quat = [tcp_quat] * len(executed_xyz)
        self._exec_path_w.write(_nav_path(now, executed_xyz, exec_quat))
        grip = PoseStamped()
        _stamp(grip.header, now)
        grip.pose.position.x, grip.pose.position.y, grip.pose.position.z = tcp_xyz
        grip.pose.orientation.x = tcp_quat[0]
        grip.pose.orientation.y = tcp_quat[1]
        grip.pose.orientation.z = tcp_quat[2]
        grip.pose.orientation.w = tcp_quat[3]
        self._grip_pose_w.write(grip)
        self._motion.write(
            _gripper_motion_markers(now, planned_xyz, executed_xyz, tcp_xyz, tcp_R, plant_gap)
        )
        markers = MarkerArray()
        cap = Marker()
        _stamp(cap.header, now)
        cap.ns = "caption"
        cap.id = 9
        cap.type = Marker.TEXT_VIEW_FACING
        cap.action = Marker.ADD
        cap.pose.position.z = 1.05
        cap.pose.orientation.w = 1.0
        cap.scale.z = 0.04
        cap.color.r = cap.color.g = cap.color.b = cap.color.a = 1.0
        cap.text = caption
        markers.markers.append(cap)
        for extra in _furniture_markers(now, objects):
            markers.markers.append(extra)
        self._markers.write(markers)
        for name, xyz in objects.items():
            pose = TransformStamped()
            _stamp(pose.header, now)
            pose.child_frame_id = f"obj_{name}"
            pose.transform.translation.x = xyz[0]
            pose.transform.translation.y = xyz[1]
            pose.transform.translation.z = xyz[2]
            pose.transform.rotation.w = 1.0
            self._object_w.write(pose)

    def set_object(self, name: str, xyz: tuple[float, float, float]) -> None:
        with self._lock:
            self.objects[name] = (float(xyz[0]), float(xyz[1]), float(xyz[2]))

    def lerp_object(
        self,
        name: str,
        dest: tuple[float, float, float],
        seconds: float = 1.2,
        alive: Any = None,
    ) -> bool:
        with self._lock:
            start = self.objects.get(name, dest)
        t0 = time.time()
        while True:
            if alive is not None and not alive():
                return False
            u = 1.0 if seconds <= 0.0 else min(1.0, (time.time() - t0) / seconds)
            lifted = min(1.0, u * 2.0 if u < 0.5 else (1.0 - u) * 2.0)
            xyz = (
                start[0] + (dest[0] - start[0]) * u,
                start[1] + (dest[1] - start[1]) * u,
                start[2] + (dest[2] - start[2]) * u + 0.14 * lifted,
            )
            self.set_object(name, xyz)
            if u >= 1.0:
                self.set_object(name, dest)
                return True
            time.sleep(0.03)


def _quat_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    return (
        float(sr * cp * cy - cr * sp * sy),
        float(cr * sp * cy + sr * cp * sy),
        float(cr * cp * sy - sr * sp * cy),
        float(cr * cp * cy + sr * sp * sy),
    )


def _mark(
    now: float,
    ns: str,
    ident: int,
    mtype: int,
    xyz: tuple[float, float, float],
    scale: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
    text: str = "",
) -> list[Marker]:
    marker = Marker()
    _stamp(marker.header, now)
    marker.ns = ns
    marker.id = ident
    marker.type = mtype
    marker.action = Marker.ADD
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = xyz
    qx, qy, qz, qw = _quat_rpy(*rpy)
    marker.pose.orientation.x = qx
    marker.pose.orientation.y = qy
    marker.pose.orientation.z = qz
    marker.pose.orientation.w = qw
    marker.scale.x, marker.scale.y, marker.scale.z = scale
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
    marker.frame_locked = True
    out = [marker]
    if text:
        label = Marker()
        _stamp(label.header, now)
        label.ns = ns
        label.id = ident + 800
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = xyz[0]
        label.pose.position.y = xyz[1]
        label.pose.position.z = xyz[2] + scale[2] * 0.5 + 0.05
        label.pose.orientation.w = 1.0
        label.scale.z = 0.032
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = text
        out.append(label)
    return out


def _furniture_markers(
    now: float, objects: dict[str, tuple[float, float, float]]
) -> list[Marker]:
    wood = (0.58, 0.38, 0.20, 1.0)
    wood_d = (0.40, 0.26, 0.14, 1.0)
    wood_l = (0.70, 0.52, 0.32, 1.0)
    items: list[Marker] = []
    # Open cabinet (panels, not a solid block).
    items.extend(_mark(now, "cabinet", 1, Marker.CUBE, (0.74, 0.228, 0.40), (0.32, 0.024, 0.80), wood))
    items.extend(_mark(now, "cabinet", 2, Marker.CUBE, (0.74, -0.228, 0.40), (0.32, 0.024, 0.80), wood))
    items.extend(_mark(now, "cabinet", 3, Marker.CUBE, (0.890, 0.0, 0.40), (0.020, 0.432, 0.80), wood_d))
    items.extend(_mark(now, "cabinet", 4, Marker.CUBE, (0.74, 0.0, 0.014), (0.31, 0.432, 0.028), wood))
    items.extend(_mark(now, "cabinet", 5, Marker.CUBE, (0.74, 0.0, 0.800), (0.336, 0.472, 0.024), wood_l, text="cabinet"))
    items.extend(_mark(now, "cabinet", 6, Marker.CUBE, (0.74, 0.0, 0.818), (0.344, 0.484, 0.016), wood_d))
    items.extend(_mark(now, "cabinet", 7, Marker.CUBE, (0.736, 0.0, 0.30), (0.296, 0.420, 0.016), wood_d))
    items.extend(_mark(now, "cabinet", 8, Marker.CUBE, (0.736, 0.0, 0.56), (0.296, 0.420, 0.016), wood_d))
    items.extend(_mark(now, "cabinet", 9, Marker.CUBE, (0.592, 0.214, 0.40), (0.024, 0.028, 0.78), wood_l))
    items.extend(_mark(now, "cabinet", 10, Marker.CUBE, (0.592, -0.214, 0.40), (0.024, 0.028, 0.78), wood_l))
    # Table.
    items.extend(_mark(now, "table", 1, Marker.CUBE, (-0.64, 0.0, 0.422), (0.60, 0.48, 0.036), wood_l, text="table"))
    items.extend(_mark(now, "table", 2, Marker.CUBE, (-0.64, 0.0, 0.400), (0.608, 0.488, 0.012), wood))
    for index, xy in enumerate(((0.24, 0.18), (0.24, -0.18), (-0.24, 0.18), (-0.24, -0.18))):
        items.extend(_mark(
            now, "table", 10 + index, Marker.CYLINDER,
            (-0.64 + xy[0], xy[1], 0.191), (0.044, 0.044, 0.382), wood,
        ))
        items.extend(_mark(
            now, "table", 20 + index, Marker.CYLINDER,
            (-0.64 + xy[0], xy[1], 0.010), (0.056, 0.056, 0.020), wood_d,
        ))
    items.extend(_mark(now, "table", 5, Marker.CUBE, (-0.42, 0.0, 0.368), (0.024, 0.32, 0.044), wood_d))
    items.extend(_mark(now, "table", 6, Marker.CUBE, (-0.86, 0.0, 0.368), (0.024, 0.32, 0.044), wood_d))
    items.extend(_mark(now, "table", 7, Marker.CUBE, (-0.64, 0.18, 0.368), (0.44, 0.024, 0.044), wood_d))
    items.extend(_mark(now, "table", 8, Marker.CUBE, (-0.64, -0.18, 0.368), (0.44, 0.024, 0.044), wood_d))
    def at(name: str, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> tuple[float, float, float]:
        x, y, z = objects[name]
        return (x + dx, y + dy, z + dz)

    glass = (0.12, 0.42, 0.26, 0.85)
    items.extend(_mark(now, "obj", 1, Marker.CYLINDER, at("bottle"), (0.054, 0.054, 0.136), glass, text="bottle"))
    items.extend(_mark(now, "obj", 2, Marker.CYLINDER, at("bottle", 0, 0, -0.006), (0.056, 0.056, 0.040), (0.93, 0.88, 0.72, 1.0)))
    items.extend(_mark(now, "obj", 3, Marker.CYLINDER, at("bottle", 0, 0, 0.094), (0.024, 0.024, 0.056), glass))
    items.extend(_mark(now, "obj", 4, Marker.CYLINDER, at("bottle", 0, 0, 0.130), (0.028, 0.028, 0.020), (0.72, 0.58, 0.18, 1.0)))
    items.extend(_mark(now, "obj", 10, Marker.SPHERE, at("apple"), (0.072, 0.068, 0.064), (0.78, 0.12, 0.10, 1.0), text="apple"))
    items.extend(_mark(now, "obj", 11, Marker.CYLINDER, at("apple", 0, 0, 0.040), (0.007, 0.007, 0.024), (0.28, 0.16, 0.08, 1.0), rpy=(0.15, 0.2, 0.0)))
    items.extend(_mark(now, "obj", 20, Marker.CYLINDER, at("cup"), (0.062, 0.062, 0.076), (0.94, 0.94, 0.96, 1.0), text="cup"))
    items.extend(_mark(now, "obj", 21, Marker.CYLINDER, at("cup", 0, 0, 0.012), (0.048, 0.048, 0.060), (0.78, 0.80, 0.84, 1.0)))
    items.extend(_mark(now, "obj", 22, Marker.CYLINDER, at("cup", 0, 0.048, 0.002), (0.014, 0.014, 0.036), (0.94, 0.94, 0.96, 1.0), rpy=(1.5708, 0.0, 0.0)))
    items.extend(_mark(now, "obj", 30, Marker.CUBE, at("book"), (0.164, 0.116, 0.032), (0.14, 0.30, 0.58, 1.0), text="book"))
    items.extend(_mark(now, "obj", 31, Marker.CUBE, at("book", -0.002, 0, 0), (0.152, 0.108, 0.026), (0.93, 0.90, 0.82, 1.0)))
    yellow = (0.94, 0.78, 0.12, 1.0)
    items.extend(_mark(now, "obj", 40, Marker.CYLINDER, at("banana"), (0.032, 0.032, 0.076), yellow, rpy=(0.0, 1.15, 0.35), text="banana"))
    items.extend(_mark(now, "obj", 41, Marker.CYLINDER, at("banana", 0.030, 0.015, 0.002), (0.030, 0.030, 0.064), yellow, rpy=(0.0, 0.85, 0.55)))
    items.extend(_mark(now, "obj", 42, Marker.CYLINDER, at("banana", 0.055, 0.032, 0.004), (0.024, 0.024, 0.048), yellow, rpy=(0.0, 0.45, 0.75)))
    purple = (0.46, 0.16, 0.40, 1.0)
    items.extend(_mark(now, "obj", 50, Marker.CYLINDER, at("vase", 0, 0, -0.062), (0.068, 0.068, 0.020), purple))
    items.extend(_mark(now, "obj", 51, Marker.SPHERE, at("vase"), (0.076, 0.076, 0.110), purple, text="vase"))
    items.extend(_mark(now, "obj", 52, Marker.CYLINDER, at("vase", 0, 0, 0.080), (0.028, 0.028, 0.064), (0.38, 0.12, 0.34, 1.0)))
    items.extend(_mark(now, "obj", 53, Marker.CYLINDER, at("vase", 0, 0, 0.116), (0.040, 0.040, 0.012), purple))
    return items


class TfChain:
    """Walk child→parent transforms into panda_link0."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._parent: dict[str, tuple[str, np.ndarray, np.ndarray]] = {}

    def ingest(self, message: TFMessage) -> None:
        with self._lock:
            for item in message.transforms:
                child = str(item.child_frame_id)
                parent = str(item.header.frame_id)
                t = item.transform.translation
                r = item.transform.rotation
                self._parent[child] = (
                    parent,
                    np.array([t.x, t.y, t.z], dtype=np.float64),
                    np.array([r.x, r.y, r.z, r.w], dtype=np.float64),
                )

    def to_world(self, frame: str, point: np.ndarray, target: str = FRAME) -> np.ndarray | None:
        pose = self.frame_in_world(frame, target)
        if pose is None:
            return None
        origin, rot = pose
        xyz = origin + rot @ np.asarray(point, dtype=np.float64).reshape(3)
        return xyz.astype(np.float32)

    def frame_in_world(
        self, frame: str, target: str = FRAME
    ) -> tuple[np.ndarray, np.ndarray] | None:
        """Origin and 3x3 rotation of ``frame`` in ``target``."""
        rot = np.eye(3, dtype=np.float64)
        origin = np.zeros(3, dtype=np.float64)
        frame_id = frame
        with self._lock:
            for _ in range(24):
                if frame_id == target:
                    return origin, rot
                edge = self._parent.get(frame_id)
                if edge is None:
                    return None
                parent, translation, quat = edge
                edge_r = _quat_to_R(quat)
                origin = edge_r @ origin + translation
                rot = edge_r @ rot
                frame_id = parent
        return None


def _class_rgba(name: str, alpha: float = 1.0) -> tuple[float, float, float, float]:
    rgb = CLASS_COLOR.get(name)
    if rgb is None:
        digest = sum(ord(ch) for ch in name) % 6
        rgb = list(CLASS_COLOR.values())[digest]
    return (float(rgb[0]), float(rgb[1]), float(rgb[2]), float(alpha))


def _detection_markers(
    now: float,
    index: int,
    name: str,
    score: float,
    xyz: tuple[float, float, float],
    quat: tuple[float, float, float, float],
    size: tuple[float, float, float],
    rot: np.ndarray,
) -> list[Marker]:
    ident = 100 * int(CLASS_LABEL.get(name, index + 7))
    fill = _class_rgba(name, 0.32)
    edge = _class_rgba(name, 1.0)
    cube = Marker()
    _stamp(cube.header, now)
    cube.ns = "det_box"
    cube.id = ident
    cube.type = Marker.CUBE
    cube.action = Marker.ADD
    cube.pose.position.x, cube.pose.position.y, cube.pose.position.z = xyz
    cube.pose.orientation.x = quat[0]
    cube.pose.orientation.y = quat[1]
    cube.pose.orientation.z = quat[2]
    cube.pose.orientation.w = quat[3]
    cube.scale.x, cube.scale.y, cube.scale.z = size
    cube.color.r, cube.color.g, cube.color.b, cube.color.a = fill
    cube.frame_locked = True
    out = [cube]
    wire = Marker()
    _stamp(wire.header, now)
    wire.ns = "det_wire"
    wire.id = ident + 1
    wire.type = Marker.LINE_LIST
    wire.action = Marker.ADD
    wire.pose.position.x, wire.pose.position.y, wire.pose.position.z = xyz
    wire.pose.orientation.x = quat[0]
    wire.pose.orientation.y = quat[1]
    wire.pose.orientation.z = quat[2]
    wire.pose.orientation.w = quat[3]
    wire.scale.x = 0.008
    wire.color.r, wire.color.g, wire.color.b, wire.color.a = edge
    wire.frame_locked = True
    hx, hy, hz = 0.5 * size[0], 0.5 * size[1], 0.5 * size[2]
    corners = (
        (-hx, -hy, -hz),
        (hx, -hy, -hz),
        (hx, hy, -hz),
        (-hx, hy, -hz),
        (-hx, -hy, hz),
        (hx, -hy, hz),
        (hx, hy, hz),
        (-hx, hy, hz),
    )
    for a, b in (
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ):
        for corner in (corners[a], corners[b]):
            point = wire.points.add()
            point.x, point.y, point.z = corner
    out.append(wire)
    axes = (edge, (0.15, 0.95, 0.35, 1.0), (0.25, 0.45, 1.0, 1.0))
    lengths = (0.12, 0.08, 0.08)
    origin = np.asarray(xyz, dtype=np.float64)
    for axis in range(3):
        arrow = Marker()
        _stamp(arrow.header, now)
        arrow.ns = "det_pose"
        arrow.id = ident + 10 + axis
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.scale.x = 0.012
        arrow.scale.y = 0.020
        arrow.scale.z = 0.016
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = axes[axis]
        arrow.frame_locked = True
        start = arrow.points.add()
        start.x, start.y, start.z = xyz
        end = arrow.points.add()
        tip = origin + rot[:, axis] * lengths[axis]
        end.x, end.y, end.z = (float(tip[0]), float(tip[1]), float(tip[2]))
        out.append(arrow)
    label = Marker()
    _stamp(label.header, now)
    label.ns = "det_label"
    label.id = ident + 20
    label.type = Marker.TEXT_VIEW_FACING
    label.action = Marker.ADD
    label.pose.position.x = xyz[0]
    label.pose.position.y = xyz[1]
    label.pose.position.z = xyz[2] + 0.5 * size[1] + 0.04
    label.pose.orientation.w = 1.0
    label.scale.z = 0.035
    label.color.r, label.color.g, label.color.b, label.color.a = edge
    label.text = f"{name} {score:.2f}"
    label.frame_locked = True
    out.append(label)
    return out


def _rotate_quat(quat: np.ndarray, point: np.ndarray) -> np.ndarray:
    return _quat_to_R(quat) @ np.asarray(point, dtype=np.float64).reshape(3)


def _quat_to_R(quat: np.ndarray) -> np.ndarray:
    x, y, z, w = (float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]))
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


LABEL_BY_ID = {str(value): key for key, value in LABEL_ID.items()}


class PoseBridge:
    """Lift YOLO + in-FoV scene objects into panda_link0 6-DoF boxes."""

    def __init__(
        self,
        node: Any,
        objects_fn: Any = None,
        joints_fn: Any = None,
    ) -> None:
        self._lock = threading.Lock()
        self._depth: Image | None = None
        self._info: CameraInfo | None = None
        self._yolo: list[Any] = []
        self._latest: dict[str, tuple[float, tuple[float, float, float]]] = {}
        self._objects_fn = objects_fn
        self._joints_fn = joints_fn
        self._urdf = _load_panda_urdf()
        self._tf = TfChain()
        self._logged = False
        self._writer = node.create_writer(
            "/automanip/detections", BoundingBoxArray, qos_depth=4
        )
        self._pose_w = node.create_writer(
            "/automanip/detection_poses", PoseArray, qos_depth=4
        )
        self._mark_w = node.create_writer(
            "/automanip/detection_markers", MarkerArray, qos_depth=4
        )
        node.create_reader("/camera/depth/image_raw", self._on_depth, Image)
        node.create_reader("/camera/camera_info", self._on_info, CameraInfo)
        node.create_reader("/perception/onnx/detect", self._on_detect, Detection2DArray)
        node.create_reader("/tf", self._tf.ingest, TFMessage)
        node.create_reader("/tf_static", self._tf.ingest, TFMessage)
        self._plant_q: tuple[float, ...] = POSES["ready"]
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def latest(
        self, name: str, max_age: float = 1.5
    ) -> tuple[float, float, float] | None:
        with self._lock:
            item = self._latest.get(name)
        if item is None:
            return None
        stamp, xyz = item
        if time.time() - stamp > max_age:
            return None
        return xyz

    def _on_depth(self, msg: Image) -> None:
        with self._lock:
            self._depth = msg

    def _on_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._info = msg

    def _camera_pose(self) -> tuple[np.ndarray, np.ndarray] | None:
        pose = self._tf.frame_in_world("camera_link")
        if pose is not None:
            return pose
        if self._urdf is None:
            return None
        with self._lock:
            arm = self._plant_q
        if self._joints_fn is not None:
            try:
                arm = tuple(self._joints_fn())
            except Exception:
                pass
        positions = {name: float(arm[i]) for i, name in enumerate(ARM) if i < len(arm)}
        positions["panda_finger_joint1"] = OPEN
        positions["panda_finger_joint2"] = OPEN
        matrix = np.asarray(
            self._urdf.link_transform("camera_link", positions), dtype=np.float64
        )
        return matrix[:3, 3].copy(), matrix[:3, :3].copy()

    def _loop(self) -> None:
        while not self._stop.wait(0.12):
            try:
                self._publish_now()
            except Exception:
                continue

    def _append_box(
        self,
        out: BoundingBoxArray,
        poses: PoseArray,
        markers: MarkerArray,
        now: float,
        index: int,
        name: str,
        score: float,
        center: np.ndarray,
        rot: np.ndarray,
        size: tuple[float, float, float],
    ) -> None:
        qx, qy, qz, qw = _quat_from_R(rot)
        box = BoundingBox()
        _stamp(box.header, now, FRAME)
        box.pose.position.x = float(center[0])
        box.pose.position.y = float(center[1])
        box.pose.position.z = float(center[2])
        box.pose.orientation.x = qx
        box.pose.orientation.y = qy
        box.pose.orientation.z = qz
        box.pose.orientation.w = qw
        box.dimensions.x, box.dimensions.y, box.dimensions.z = size
        box.value = float(score)
        box.label = int(CLASS_LABEL.get(name, index + 7))
        out.boxes.append(box)
        pose = poses.poses.add()
        pose.position.CopyFrom(box.pose.position)
        pose.orientation.CopyFrom(box.pose.orientation)
        markers.markers.extend(
            _detection_markers(
                now,
                index,
                name,
                score,
                (float(center[0]), float(center[1]), float(center[2])),
                (qx, qy, qz, qw),
                size,
                rot,
            )
        )

    def _publish_now(self) -> None:
        now = time.time()
        cam = self._camera_pose()
        out = BoundingBoxArray()
        poses = PoseArray()
        markers = MarkerArray()
        _stamp(out.header, now, FRAME)
        _stamp(poses.header, now, FRAME)
        if cam is None:
            self._writer.write(out)
            self._pose_w.write(poses)
            self._mark_w.write(markers)
            return
        origin, rot = cam
        with self._lock:
            depth = self._depth
            info = self._info
            yolo = list(self._yolo)
        used: set[str] = set()
        shown: set[str] = set()
        index = 0
        if depth is not None and depth.height > 0 and depth.width > 0:
            fx, fy, cx, cy = _intrinsics(info, depth)
            depth_map = np.frombuffer(depth.data, dtype=np.float32).reshape(
                int(depth.height), int(depth.width)
            )
            half_h = (depth.width * 0.5) / max(fx, 1e-6)
            half_v = (depth.height * 0.5) / max(fy, 1e-6)
            for det in yolo:
                raw = ""
                score = 0.0
                if det.results:
                    raw = str(det.results[0].hypothesis.class_id).strip().lower()
                    score = float(det.results[0].hypothesis.score)
                name = LABEL_BY_ID.get(raw, raw)
                if name not in CLASS_LABEL or score < DET_MIN_SCORE:
                    continue
                u = float(det.bbox.center.position.x)
                v = float(det.bbox.center.position.y)
                z = _sample_depth(depth_map, u, v)
                if not np.isfinite(z) or z < 0.08 or z > 1.6:
                    continue
                ox = (u - cx) * z / fx
                oy = (v - cy) * z / fy
                if abs(ox) > half_h * z * 1.15 or abs(oy) > half_v * z * 1.15:
                    continue
                link = np.array([z, -oy, ox], dtype=np.float64)
                world = origin + rot @ link
                if float(world[2]) < DET_MIN_Z:
                    continue
                dx, dy, dz = CLASS_BOX.get(
                    name, (CLASS_DEPTH.get(name, 0.06), 0.08, 0.08)
                )
                sx = max(0.04, float(det.bbox.size_x) * z / fx)
                sy = max(0.04, float(det.bbox.size_y) * z / fy)
                if sx > DET_MAX_EDGE or sy > DET_MAX_EDGE:
                    continue
                size = (max(float(dx), 0.03), max(float(sy), 0.04), max(float(sx), 0.04))
                center = world + rot[:, 0] * (0.5 * size[0])
                if float(center[2]) < DET_MIN_Z:
                    continue
                self._append_box(
                    out, poses, markers, now, index, name or f"det{index}",
                    score, center, rot, size,
                )
                shown.add(name)
                if name:
                    used.add(name)
                    with self._lock:
                        self._latest[name] = (
                            now,
                            (float(center[0]), float(center[1]), float(center[2])),
                        )
                index += 1
        objects = {}
        if self._objects_fn is not None:
            try:
                objects = dict(self._objects_fn())
            except Exception:
                objects = {}
        half_h = math.tan(math.radians(49.4) * 0.5)
        half_v = math.tan(math.radians(38.0) * 0.5)
        for name, xyz in objects.items():
            if name in used:
                continue
            point = np.asarray(xyz, dtype=np.float64)
            local = rot.T @ (point - origin)
            if local[0] < 0.10 or local[0] > 1.6:
                continue
            if abs(local[2]) > half_h * local[0] * 1.15:
                continue
            if abs(local[1]) > half_v * local[0] * 1.15:
                continue
            if float(point[2]) < DET_MIN_Z:
                continue
            size = CLASS_BOX.get(name, (0.07, 0.07, 0.07))
            toward = origin - point
            toward[2] = 0.0
            if float(np.linalg.norm(toward)) < 1e-4:
                obj_rot = np.eye(3)
            else:
                x_axis = toward / np.linalg.norm(toward)
                z_axis = np.array([0.0, 0.0, 1.0])
                y_axis = np.cross(z_axis, x_axis)
                if float(np.linalg.norm(y_axis)) < 1e-4:
                    obj_rot = rot
                else:
                    y_axis /= np.linalg.norm(y_axis)
                    x_axis = np.cross(y_axis, z_axis)
                    obj_rot = np.stack([x_axis, y_axis, z_axis], axis=1)
            self._append_box(
                out, poses, markers, now, index, name, 1.0, point, obj_rot, size
            )
            shown.add(name)
            with self._lock:
                self._latest[name] = (now, (float(point[0]), float(point[1]), float(point[2])))
            index += 1
        for name, label in CLASS_LABEL.items():
            if name in shown:
                continue
            ident = 100 * int(label)
            for ns, extra in (
                ("det_box", 0),
                ("det_wire", 1),
                ("det_pose", 10),
                ("det_pose", 11),
                ("det_pose", 12),
                ("det_label", 20),
            ):
                gone = Marker()
                _stamp(gone.header, now, FRAME)
                gone.ns = ns
                gone.id = ident + extra
                gone.action = Marker.DELETE
                markers.markers.append(gone)
        if not self._logged and out.boxes:
            print(f"[manip-demo] 3D detections={len(out.boxes)} in panda_link0")
            self._logged = True
        self._writer.write(out)
        self._pose_w.write(poses)
        self._mark_w.write(markers)

    def _on_detect(self, msg: Detection2DArray) -> None:
        with self._lock:
            self._yolo = list(msg.detections)


def _intrinsics(info: CameraInfo | None, depth: Image) -> tuple[float, float, float, float]:
    if info is not None and len(info.k) >= 6:
        fx, fy, cx, cy = float(info.k[0]), float(info.k[4]), float(info.k[2]), float(info.k[5])
        if fx > 1.0 and fy > 1.0:
            return fx, fy, cx, cy
    height = max(1, int(depth.height))
    width = max(1, int(depth.width))
    fy = height / (2.0 * np.tan(np.deg2rad(58.0) / 2.0))
    fx = fy * (width / height)
    return float(fx), float(fy), width * 0.5, height * 0.5


def _sample_depth(depth: np.ndarray, u: float, v: float, radius: int = 3) -> float:
    rows, cols = depth.shape
    col = int(round(u))
    row = int(round(v))
    if row < 0 or col < 0 or row >= rows or col >= cols:
        return float("nan")
    patch = depth[
        max(0, row - radius) : min(rows, row + radius + 1),
        max(0, col - radius) : min(cols, col + radius + 1),
    ]
    finite = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 2.5)]
    if finite.size == 0:
        return float("nan")
    return float(np.median(finite))
