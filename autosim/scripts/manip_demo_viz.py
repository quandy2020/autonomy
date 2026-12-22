# Copyright 2026 The Openbot Authors (duyongquan)
"""MoveIt-style overlays for the Panda plant: query ghosts, trail, wall, gripper."""

from __future__ import annotations

import threading
import time
from typing import Any

from automsgs.msgs.sensor_msgs.joint_state_pb2 import JointState
from automsgs.msgs.trajectory_msgs.joint_trajectory_pb2 import JointTrajectory
from automsgs.msgs.trajectory_msgs.joint_trajectory_point_pb2 import JointTrajectoryPoint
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
    "grasp": (0.7, -0.4, 0.1, -2.1, 0.0, 1.85, 0.785),
    "place": (-0.55, -0.35, -0.1, -2.05, 0.0, 1.8, 0.785),
}
WALL = {"x": 0.38, "y": 0.22, "z": 0.28, "sx": 0.06, "sy": 0.06, "sz": 0.55}
OPEN = 0.04
CLOSED = 0.0


def _stamp(header: Any, now: float, frame: str = FRAME) -> None:
    header.stamp.sec = int(now)
    header.stamp.nanosec = int((now % 1.0) * 1e9)
    header.frame_id = frame


def joint_state(arm: tuple[float, ...] | list[float], gap: float, now: float) -> JointState:
    msg = JointState()
    _stamp(msg.header, now)
    msg.name.extend(ARM + FINGERS)
    msg.position.extend(list(arm) + [gap, gap])
    return msg


class ScenePublisher:
    def __init__(self, node: Any) -> None:
        self._lock = threading.Lock()
        self.show_wall = False
        self.caption = "Franka Panda + gripper"
        self.start_q = POSES["home"]
        self.goal_q = POSES["ready"]
        self.gap = OPEN
        self._waypoints: list[tuple[float, ...]] = []
        self._trail_q: tuple[float, ...] | None = None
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
        self._grip_w = node.create_writer(
            "/gripper_controller/joint_trajectory", JointTrajectory, qos_depth=2
        )
        node.create_reader(
            "/automanip/display_planned_path", self._on_traj, JointTrajectory
        )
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

    def gripper(self, gap: float, duration: float = 0.6) -> None:
        self.gap = gap
        traj = JointTrajectory()
        now = time.time()
        _stamp(traj.header, now)
        traj.joint_names.extend(FINGERS)
        end = traj.points.add()
        end.positions.extend([gap, gap])
        end.time_from_start.nanosec = int(duration * 1e9)
        self._grip_w.write(traj)

    def play_trail(self, seconds: float = 3.0) -> None:
        with self._lock:
            points = list(self._waypoints)
        if len(points) < 2:
            return
        t0 = time.time()
        while time.time() - t0 < seconds:
            u = (time.time() - t0) / seconds
            index = min(len(points) - 1, int(u * (len(points) - 1)))
            with self._lock:
                self._trail_q = points[index]
            time.sleep(0.04)
        with self._lock:
            self._trail_q = points[-1]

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
        with self._lock:
            self._waypoints = points
            self._trail_q = None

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
            wall = self.show_wall
            caption = self.caption
        self._start_w.write(joint_state(start_q, gap, now))
        self._goal_w.write(joint_state(goal_q, gap, now))
        if trail_q is not None:
            self._trail_w.write(joint_state(trail_q, gap, now))
        markers = MarkerArray()
        if wall:
            cube = Marker()
            _stamp(cube.header, now)
            cube.ns = "wall"
            cube.id = 1
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose.position.x = WALL["x"]
            cube.pose.position.y = WALL["y"]
            cube.pose.position.z = WALL["z"]
            cube.pose.orientation.w = 1.0
            cube.scale.x = WALL["sx"]
            cube.scale.y = WALL["sy"]
            cube.scale.z = WALL["sz"]
            cube.color.r, cube.color.g, cube.color.b, cube.color.a = (
                0.85,
                0.2,
                0.15,
                0.45,
            )
            cube.frame_locked = True
            markers.markers.append(cube)
            text = Marker()
            _stamp(text.header, now)
            text.ns = "wall"
            text.id = 2
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = WALL["x"]
            text.pose.position.y = WALL["y"]
            text.pose.position.z = WALL["z"] + 0.32
            text.pose.orientation.w = 1.0
            text.scale.z = 0.05
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = "obstacle"
            markers.markers.append(text)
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
        self._markers.write(markers)
