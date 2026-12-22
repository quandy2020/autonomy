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

"""Encode and decode automsgs protobufs for the sensor–actuator bridge."""

from __future__ import annotations

import math
from typing import Any, Mapping, Optional, Sequence, Tuple, Union

import numpy as np

from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
from automsgs.msgs.geometry_msgs.twist_pb2 import Twist
from automsgs.msgs.geometry_msgs.twist_stamped_pb2 import TwistStamped
from automsgs.msgs.map_msgs.occupancy_grid_pb2 import OccupancyGrid
from automsgs.msgs.nav_msgs.odometry_pb2 import Odometry
from automsgs.msgs.nav_msgs.path_pb2 import Path
from automsgs.msgs.builtin_interfaces.time_pb2 import Time
from automsgs.msgs.sensor_msgs.camera_info_pb2 import CameraInfo
from automsgs.msgs.sensor_msgs.image_pb2 import Image
from automsgs.msgs.sensor_msgs.imu_pb2 import Imu
from automsgs.msgs.sensor_msgs.joint_state_pb2 import JointState
from automsgs.msgs.sensor_msgs.laser_scan_pb2 import LaserScan
from automsgs.msgs.sensor_msgs.point_cloud2_pb2 import PointCloud2
from automsgs.msgs.sensor_msgs.point_field_pb2 import PointField
from automsgs.msgs.sensor_msgs.range_pb2 import Range
from automsgs.msgs.tf2_msgs.tf_message_pb2 import TFMessage
from automsgs.msgs.std_msgs.string_pb2 import String
from automsgs.msgs.visualization_msgs.marker_pb2 import Marker


class Messages:
    """Stateless helpers: NumPy / geometry quantities ↔ automsgs protobufs."""

    @staticmethod
    def encode_string(data: str) -> String:
        """Build a ``std_msgs.String`` (e.g. ``/robot_description`` URDF XML)."""
        message = String()
        message.data = str(data)
        return message

    @staticmethod
    def set_header(header: object, stamp: Tuple[int, int], frame_id: str) -> None:
        """Fill standard ``Header`` fields.

        Args:
            header: Protobuf header with ``stamp`` and ``frame_id``.
            stamp: ``(sec, nanosec)``.
            frame_id: Frame name.
        """
        header.stamp.sec = int(stamp[0])
        header.stamp.nanosec = int(stamp[1])
        header.frame_id = frame_id

    @staticmethod
    def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
        """Convert planar heading to a quaternion (rotation about z).

        Args:
            yaw: Heading (rad).

        Returns:
            ``(x, y, z, w)``.
        """
        half = 0.5 * yaw
        return (0.0, 0.0, math.sin(half), math.cos(half))

    @staticmethod
    def rpy_to_quaternion(
        roll: float, pitch: float, yaw: float
    ) -> Tuple[float, float, float, float]:
        """URDF fixed-axis RPY → quaternion (``R = Rz(yaw) Ry(pitch) Rx(roll)``).

        Args:
            roll: Rotation about X (rad).
            pitch: Rotation about Y (rad).
            yaw: Rotation about Z (rad).

        Returns:
            ``(x, y, z, w)``.
        """
        half_roll = 0.5 * float(roll)
        half_pitch = 0.5 * float(pitch)
        half_yaw = 0.5 * float(yaw)
        cr = math.cos(half_roll)
        sr = math.sin(half_roll)
        cp = math.cos(half_pitch)
        sp = math.sin(half_pitch)
        cy = math.cos(half_yaw)
        sy = math.sin(half_yaw)
        return (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )

    @staticmethod
    def rotation_to_quaternion(
        rotation: np.ndarray,
    ) -> Tuple[float, float, float, float]:
        """Rotation matrix → ``(x, y, z, w)`` quaternion (Shepperd's method).

        Args:
            rotation: ``3×3`` orthonormal matrix.

        Returns:
            Unit quaternion ``(x, y, z, w)``.
        """
        matrix = np.asarray(rotation, dtype=float).reshape(3, 3)
        trace = float(matrix[0, 0] + matrix[1, 1] + matrix[2, 2])
        if trace > 0.0:
            scale = math.sqrt(trace + 1.0) * 2.0
            w = 0.25 * scale
            x = (matrix[2, 1] - matrix[1, 2]) / scale
            y = (matrix[0, 2] - matrix[2, 0]) / scale
            z = (matrix[1, 0] - matrix[0, 1]) / scale
        elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
            scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
            w = (matrix[2, 1] - matrix[1, 2]) / scale
            x = 0.25 * scale
            y = (matrix[0, 1] + matrix[1, 0]) / scale
            z = (matrix[0, 2] + matrix[2, 0]) / scale
        elif matrix[1, 1] > matrix[2, 2]:
            scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
            w = (matrix[0, 2] - matrix[2, 0]) / scale
            x = (matrix[0, 1] + matrix[1, 0]) / scale
            y = 0.25 * scale
            z = (matrix[1, 2] + matrix[2, 1]) / scale
        else:
            scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
            w = (matrix[1, 0] - matrix[0, 1]) / scale
            x = (matrix[0, 2] + matrix[2, 0]) / scale
            y = (matrix[1, 2] + matrix[2, 1]) / scale
            z = 0.25 * scale
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if norm < 1e-12:
            return (0.0, 0.0, 0.0, 1.0)
        return (x / norm, y / norm, z / norm, w / norm)

    @staticmethod
    def diagonal_covariance(values: Sequence[float], size: int = 36) -> list:
        """Build a row-major covariance with diagonal ``values`` (rest zero)."""
        dim = int(round(math.sqrt(int(size))))
        cov = [0.0] * int(size)
        for index, value in enumerate(values):
            if index >= dim:
                break
            cov[index * dim + index] = float(value)
        return cov

    @staticmethod
    def camera_intrinsics(
        width: int, height: int, hfov_deg: float, vfov_deg: float | None = None
    ) -> list:
        """Pinhole ``K`` from horizontal and vertical FOV (degrees).

        ``fx`` comes from ``hfov_deg`` and ``width``. ``fy`` comes from
        ``vfov_deg`` and ``height``. Omitting ``vfov_deg`` keeps square pixels
        (``fy == fx``).
        """
        hfov = math.radians(float(hfov_deg))
        fx = 0.5 * float(width) / max(math.tan(0.5 * hfov), 1e-6)
        if vfov_deg is None:
            fy = fx
        else:
            vfov = math.radians(float(vfov_deg))
            fy = 0.5 * float(height) / max(math.tan(0.5 * vfov), 1e-6)
        cx = 0.5 * float(width)
        cy = 0.5 * float(height)
        return [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]

    @classmethod
    def encode_twist_stamped(
        cls,
        linear_x: float,
        angular_z: float,
        stamp: Tuple[int, int],
        frame_id: str = "base_link",
    ) -> TwistStamped:
        """Build a planar ``geometry_msgs.TwistStamped`` for ``cmd_vel``.

        Args:
            linear_x: Forward speed (m/s).
            angular_z: Yaw rate (rad/s).
            stamp: Timestamp ``(sec, nanosec)``.
            frame_id: Twist frame (usually ``base_link``).

        Returns:
            Populated :class:`TwistStamped`.
        """
        message = TwistStamped()
        cls.set_header(message.header, stamp, frame_id)
        message.twist.linear.x = float(linear_x)
        message.twist.angular.z = float(angular_z)
        return message

    @classmethod
    def encode_twist(cls, linear_x: float, angular_z: float) -> Twist:
        """Build a bare planar ``geometry_msgs.Twist`` for ``cmd_vel``.

        Args:
            linear_x: Forward speed (m/s).
            angular_z: Yaw rate (rad/s).

        Returns:
            Populated :class:`Twist` (no header, no timestamp).
        """
        message = Twist()
        message.linear.x = float(linear_x)
        message.angular.z = float(angular_z)
        return message

    @classmethod
    def encode_laser_scan(
        cls,
        ranges: np.ndarray,
        stamp: Tuple[int, int],
        frame_id: str,
        angle_min: float,
        angle_max: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        scan_time: float,
        intensities: np.ndarray | None = None,
        time_increment: float | None = None,
    ) -> LaserScan:
        """Build a ``sensor_msgs.LaserScan``.

        Args:
            ranges: Range array (m).
            stamp: Timestamp ``(sec, nanosec)``.
            frame_id: Laser frame.
            angle_min: Start angle (rad).
            angle_max: End angle (rad).
            angle_increment: Angular resolution (rad).
            range_min: Minimum valid range (m).
            range_max: Maximum valid range (m).
            scan_time: Full-scan duration (s).
            intensities: Optional intensity array.
            time_increment: Duration between beams (s); derived from
                ``scan_time`` and the beam count when ``None``.

        Returns:
            Populated :class:`LaserScan`.
        """
        message = LaserScan()
        cls.set_header(message.header, stamp, frame_id)
        message.angle_min = float(angle_min)
        message.angle_max = float(angle_max)
        message.angle_increment = float(angle_increment)
        count = int(np.asarray(ranges).size)
        if time_increment is None:
            time_increment = float(scan_time) / max(count - 1, 1)
        message.time_increment = float(time_increment)
        message.scan_time = float(scan_time)
        message.range_min = float(range_min)
        message.range_max = float(range_max)
        message.ranges.extend(float(value) for value in ranges.reshape(-1))
        if intensities is not None:
            message.intensities.extend(float(value) for value in intensities.reshape(-1))
        return message

    @classmethod
    def encode_joint_state(
        cls,
        names: Sequence[str],
        positions: Sequence[float],
        stamp: Tuple[int, int],
        frame_id: str = "",
        velocities: Sequence[float] | None = None,
        efforts: Sequence[float] | None = None,
    ) -> JointState:
        """Build a ``sensor_msgs.JointState``."""
        message = JointState()
        cls.set_header(message.header, stamp, frame_id)
        message.name.extend(str(n) for n in names)
        message.position.extend(float(v) for v in positions)
        if velocities is not None:
            message.velocity.extend(float(v) for v in velocities)
        if efforts is not None:
            message.effort.extend(float(v) for v in efforts)
        return message

    @staticmethod
    def pack_rgb_uint32(colors: np.ndarray) -> np.ndarray:
        """Pack ``Nx3`` uint8 RGB rows into packed ``uint32`` (rviz / PCL convention).

        Args:
            colors: ``Nx3`` RGB in ``[0, 255]``.

        Returns:
            ``(N,)`` uint32 array.
        """
        array = np.asarray(colors, dtype=np.uint8).reshape(-1, 3)
        r = array[:, 0].astype(np.uint32)
        g = array[:, 1].astype(np.uint32)
        b = array[:, 2].astype(np.uint32)
        return (r << 16) | (g << 8) | b

    @staticmethod
    def project_depth_to_points(
        depth: np.ndarray,
        camera_matrix: Sequence[float],
        *,
        stride: int = 1,
        min_depth: float = 0.1,
        max_depth: float = 4.0,
    ) -> np.ndarray:
        """Project a depth image to ROS optical-frame XYZ (x right, y down, z forward)."""
        array = np.asarray(depth, dtype=np.float32)
        if array.ndim != 2 or len(camera_matrix) < 9:
            return np.zeros((0, 3), dtype=np.float32)
        fx = float(camera_matrix[0])
        fy = float(camera_matrix[4])
        cx = float(camera_matrix[2])
        cy = float(camera_matrix[5])
        if fx <= 0.0 or fy <= 0.0:
            return np.zeros((0, 3), dtype=np.float32)

        step = max(1, int(stride))
        height, width = array.shape[:2]
        us = np.arange(0, width, step, dtype=np.float32)
        vs = np.arange(0, height, step, dtype=np.float32)
        uu, vv = np.meshgrid(us, vs, indexing="xy")
        d = array[vv.astype(int), uu.astype(int)]
        valid = np.isfinite(d) & (d > min_depth) & (d < max_depth)
        if not np.any(valid):
            return np.zeros((0, 3), dtype=np.float32)
        d = d[valid]
        u = uu[valid]
        v = vv[valid]
        x = (u - cx) * d / fx
        y = (v - cy) * d / fy
        z = d
        return np.stack([x, y, z], axis=1).astype(np.float32)

    @staticmethod
    def optical_to_camera_link(points: np.ndarray) -> np.ndarray:
        """OpenCV optical (X right, Y down, Z forward) → REP-103 camera_link."""
        array = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        if array.size == 0:
            return array
        return np.stack(
            [array[:, 2], -array[:, 0], -array[:, 1]], axis=1
        ).astype(np.float32)

    @classmethod
    def encode_point_cloud2(
        cls,
        points: np.ndarray,
        stamp: Tuple[int, int],
        frame_id: str,
        *,
        intensity: np.ndarray | None = None,
        rgb: np.ndarray | None = None,
        ring: np.ndarray | None = None,
    ) -> PointCloud2:
        """Build a ``sensor_msgs.PointCloud2`` with optional intensity / rgb / ring.

        Args:
            points: ``Nx3`` float array in the sensor frame; ``N`` may be 0.
            stamp: Timestamp ``(sec, nanosec)``.
            frame_id: Point-cloud frame.
            intensity: Optional per-point float32 intensity (length ``N``).
            rgb: Optional ``Nx3`` uint8 RGB or ``(N,)`` packed uint32.
            ring: Optional per-point float32 vertical ring id (length ``N``).

        Returns:
            Populated :class:`PointCloud2` with ``is_dense=False``.
        """
        array = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        count = int(array.shape[0])
        has_intensity = intensity is not None and count > 0
        has_rgb = rgb is not None and count > 0
        has_ring = ring is not None and count > 0

        dtype_fields: list[tuple[str, str]] = [
            ("x", "f4"),
            ("y", "f4"),
            ("z", "f4"),
        ]
        if has_intensity:
            dtype_fields.append(("intensity", "f4"))
        if has_rgb:
            # Match autonomy_ros ply.py convention: packed 0x00RRGGBB stored
            # as uint32 in the PointCloud2 data buffer.
            dtype_fields.append(("rgb", "u4"))
        if has_ring:
            dtype_fields.append(("ring", "f4"))

        structured = np.zeros(count, dtype=np.dtype(dtype_fields))
        if count > 0:
            structured["x"] = array[:, 0]
            structured["y"] = array[:, 1]
            structured["z"] = array[:, 2]
            if has_intensity:
                structured["intensity"] = np.asarray(intensity, dtype=np.float32).reshape(-1)
            if has_rgb:
                rgb_array = np.asarray(rgb)
                if rgb_array.ndim == 2 and rgb_array.shape[1] == 3:
                    packed = cls.pack_rgb_uint32(rgb_array)
                else:
                    packed = rgb_array.reshape(-1).astype(np.uint32)
                structured["rgb"] = packed
            if has_ring:
                structured["ring"] = np.asarray(ring, dtype=np.float32).reshape(-1)

        message = PointCloud2()
        cls.set_header(message.header, stamp, frame_id)
        message.height = 1
        message.width = count
        message.is_bigendian = False
        message.point_step = int(structured.dtype.itemsize) if count > 0 else 12
        message.row_step = int(message.point_step * message.width)
        message.is_dense = False

        offset = 0
        for name, dtype in dtype_fields:
            field = message.fields.add()
            field.name = name
            field.offset = offset
            # rgb uses UINT32 to match autonomy_ros / PCL PointXYZRGB convention.
            field.datatype = PointField.UINT32 if name == "rgb" else PointField.FLOAT32
            field.count = 1
            offset += 4

        message.data = structured.tobytes() if count > 0 else b""
        return message

    @classmethod
    def encode_image(
        cls,
        image: np.ndarray,
        stamp: Tuple[int, int],
        frame_id: str,
        encoding: str,
    ) -> Image:
        """Build a ``sensor_msgs.Image``.

        Args:
            image: ``HxW`` or ``HxWxC`` array.
            stamp: Timestamp.
            frame_id: Camera frame.
            encoding: e.g. ``rgb8``, ``32FC1``.

        Returns:
            Populated :class:`Image`.
        """
        message = Image()
        cls.set_header(message.header, stamp, frame_id)
        array = np.asarray(image)
        # Habitat color sensors are often HxWx4 RGBA while callers request rgb8.
        # Publishing RGBA bytes with encoding=rgb8 breaks viewers that stride by 3.
        if (
            array.ndim == 3
            and array.shape[2] == 4
            and encoding in ("rgb8", "bgr8", "8UC3")
        ):
            array = np.ascontiguousarray(array[:, :, :3])
        if array.ndim == 3 and array.shape[2] == 1:
            array = np.ascontiguousarray(array[:, :, 0])
        if array.ndim == 2:
            height, width = array.shape
            channels = 1
        else:
            height, width, channels = array.shape
        message.height = int(height)
        message.width = int(width)
        message.encoding = encoding
        message.is_bigendian = False
        message.step = int(width * channels * array.dtype.itemsize)
        message.data = np.ascontiguousarray(array).tobytes()
        return message

    @classmethod
    def encode_camera_info(
        cls,
        stamp: Tuple[int, int],
        frame_id: str,
        width: int,
        height: int,
        camera_matrix: Sequence[float],
        projection: Sequence[float] | None = None,
    ) -> CameraInfo:
        """Build a ``sensor_msgs.CameraInfo``.

        Args:
            stamp: Timestamp.
            frame_id: Camera frame.
            width: Image width in pixels.
            height: Image height in pixels.
            camera_matrix: Row-major intrinsic ``K`` of length 9.
            projection: Optional projection ``P`` of length 12; derived from ``K`` if omitted.

        Returns:
            Populated :class:`CameraInfo`.

        Raises:
            ValueError: If ``camera_matrix`` length is not 9.
        """
        message = CameraInfo()
        cls.set_header(message.header, stamp, frame_id)
        message.width = int(width)
        message.height = int(height)
        message.distortion_model = "plumb_bob"
        message.d.extend([0.0, 0.0, 0.0, 0.0, 0.0])
        matrix = [float(value) for value in camera_matrix]
        if len(matrix) != 9:
            raise ValueError("camera matrix K must have length 9")
        message.k.extend(matrix)
        message.r.extend([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
        if projection is None:
            fx, fy, cx, cy = matrix[0], matrix[4], matrix[2], matrix[5]
            projection = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        message.p.extend(float(value) for value in projection)
        return message

    @classmethod
    def encode_inertial(
        cls,
        stamp: Tuple[int, int],
        frame_id: str,
        orientation: Tuple[float, float, float, float],
        angular_velocity: Tuple[float, float, float],
        linear_acceleration: Tuple[float, float, float],
        gyro_variance: float = 0.0,
        accel_variance: float = 0.0,
        orientation_variance: float | None = 0.0,
    ) -> Imu:
        """Build a ``sensor_msgs.Imu``.

        Args:
            stamp: Timestamp.
            frame_id: IMU frame.
            orientation: Quaternion ``(x, y, z, w)``.
            angular_velocity: Angular velocity ``(wx, wy, wz)`` (rad/s).
            linear_acceleration: Linear acceleration ``(ax, ay, az)`` (m/s²).
            gyro_variance: Diagonal angular-velocity variance (rad²/s²).
            accel_variance: Diagonal linear-acceleration variance ((m/s²)²).
            orientation_variance: Diagonal orientation variance (rad²).
                ``None`` marks the orientation as unknown (``-1`` in
                ``orientation_covariance[0]``), per ``sensor_msgs/Imu``.

        Returns:
            Populated :class:`Imu`.
        """
        message = Imu()
        cls.set_header(message.header, stamp, frame_id)
        message.orientation.x = orientation[0]
        message.orientation.y = orientation[1]
        message.orientation.z = orientation[2]
        message.orientation.w = orientation[3]
        message.angular_velocity.x = angular_velocity[0]
        message.angular_velocity.y = angular_velocity[1]
        message.angular_velocity.z = angular_velocity[2]
        message.linear_acceleration.x = linear_acceleration[0]
        message.linear_acceleration.y = linear_acceleration[1]
        message.linear_acceleration.z = linear_acceleration[2]
        if orientation_variance is None:
            message.orientation_covariance.extend([-1.0] + [0.0] * 8)
        else:
            ov = float(orientation_variance)
            message.orientation_covariance.extend(
                cls.diagonal_covariance([ov, ov, ov], 9)
            )
        gv = float(gyro_variance)
        av = float(accel_variance)
        message.angular_velocity_covariance.extend(cls.diagonal_covariance([gv, gv, gv], 9))
        message.linear_acceleration_covariance.extend(cls.diagonal_covariance([av, av, av], 9))
        return message

    @classmethod
    def encode_range(
        cls,
        stamp: Tuple[int, int],
        frame_id: str,
        distance: float,
        min_range: float,
        max_range: float,
        field_of_view: float = 0.0349,
        radiation_type: int = 1,
    ) -> Range:
        """Build a ``sensor_msgs.Range`` for one ToF or cliff beam.

        Args:
            stamp: Timestamp.
            frame_id: Beam frame; the ray leaves along its ``+x`` axis.
            distance: Measured range (m).
            min_range: Lower reportable bound (m).
            max_range: Upper reportable bound (m).
            field_of_view: Beam width (rad).
            radiation_type: 0 ultrasound, 1 infrared.

        Returns:
            Populated :class:`Range`; out-of-range readings become ``inf``,
            matching the ROS convention for "no return".
        """
        message = Range()
        cls.set_header(message.header, stamp, frame_id)
        message.radiation_type = int(radiation_type)
        message.field_of_view = float(field_of_view)
        message.min_range = float(min_range)
        message.max_range = float(max_range)
        measured = float(distance)
        if (
            not math.isfinite(measured)
            or measured < float(min_range)
            or measured > float(max_range)
        ):
            measured = float("inf")
        message.range = measured
        return message

    @classmethod
    @staticmethod
    def planar_odometry_finite(
        x: float,
        y: float,
        yaw: float,
        linear: float = 0.0,
        angular: float = 0.0,
    ) -> bool:
        """Return True when planar odometry scalars are all finite."""
        return all(
            math.isfinite(float(value))
            for value in (x, y, yaw, linear, angular)
        )

    @classmethod
    def encode_odometry(
        cls,
        x: float,
        y: float,
        yaw: float,
        linear: float,
        angular: float,
        stamp: Tuple[int, int],
        frame_id: str,
        child_frame_id: str,
        pose_variance: float = 0.0,
        twist_variance: float = 0.0,
    ) -> Odometry:
        """Build a planar ``nav_msgs.Odometry``.

        Args:
            x: Odometry x (m).
            y: Odometry y (m).
            yaw: Heading (rad).
            linear: Linear speed (m/s).
            angular: Angular speed (rad/s).
            stamp: Timestamp.
            frame_id: Parent frame (usually ``odom``).
            child_frame_id: Child frame (usually ``base_link``).
            pose_variance: Diagonal pose variance for x/y/yaw.
            twist_variance: Diagonal twist variance for vx/wz.

        Returns:
            Populated :class:`Odometry`.

        Raises:
            ValueError: If any pose/twist scalar is non-finite (Atlas rejects
                zero-norm quaternions and non-finite poses as invalid odom).
        """
        if not cls.planar_odometry_finite(x, y, yaw, linear, angular):
            raise ValueError(
                "non-finite planar odometry "
                f"(x={x!r}, y={y!r}, yaw={yaw!r}, "
                f"linear={linear!r}, angular={angular!r})"
            )
        if not child_frame_id:
            raise ValueError("odometry child_frame_id must be non-empty")
        message = Odometry()
        cls.set_header(message.header, stamp, frame_id)
        message.child_frame_id = child_frame_id
        qx, qy, qz, qw = cls.yaw_to_quaternion(yaw)
        pose = message.pose.pose
        cls.set_header(pose.header, stamp, frame_id)
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        pv = float(pose_variance)
        tv = float(twist_variance)
        message.pose.covariance.extend(
            cls.diagonal_covariance([pv, pv, 0.0, 0.0, 0.0, pv], 36)
        )
        message.twist.twist.linear.x = float(linear)
        message.twist.twist.angular.z = float(angular)
        message.twist.covariance.extend(
            cls.diagonal_covariance([tv, 0.0, 0.0, 0.0, 0.0, tv], 36)
        )
        return message

    @classmethod
    def encode_path(
        cls,
        poses: Sequence[Tuple[float, float, float, Tuple[int, int]]],
        stamp: Tuple[int, int],
        frame_id: str,
    ) -> Path:
        """Build ``nav_msgs.Path`` from planar ``(x, y, yaw, stamp)`` samples.

        Args:
            poses: Trajectory samples in ``frame_id``.
            stamp: Header stamp (usually latest sample).
            frame_id: Path frame (typically ``odom``).

        Returns:
            Populated :class:`Path`.
        """
        message = Path()
        cls.set_header(message.header, stamp, frame_id)
        for x, y, yaw, pose_stamp in poses:
            message.poses.append(
                cls.encode_pose_stamped(x, y, yaw, pose_stamp, frame_id)
            )
        return message

    @classmethod
    def encode_transform(
        cls,
        stamp: Tuple[int, int],
        parent: str,
        child: str,
        xyz: Tuple[float, float, float],
        yaw: float = 0.0,
        rpy: Optional[Tuple[float, float, float]] = None,
    ):
        """Build one ``TransformStamped`` (used inside ``TFMessage``).

        Prefer ``rpy`` (full URDF joint origin) when set; otherwise planar ``yaw``.
        """
        from automsgs.msgs.geometry_msgs.transform_stamped_pb2 import TransformStamped

        message = TransformStamped()
        cls.set_header(message.header, stamp, parent)
        message.child_frame_id = child
        message.transform.translation.x = float(xyz[0])
        message.transform.translation.y = float(xyz[1])
        message.transform.translation.z = float(xyz[2])
        if rpy is not None:
            qx, qy, qz, qw = cls.rpy_to_quaternion(rpy[0], rpy[1], rpy[2])
        else:
            qx, qy, qz, qw = cls.yaw_to_quaternion(yaw)
        message.transform.rotation.x = qx
        message.transform.rotation.y = qy
        message.transform.rotation.z = qz
        message.transform.rotation.w = qw
        return message
    @classmethod
    def encode_tf_message(cls, transforms: Sequence[object]) -> TFMessage:
        """Pack transforms into a ``TFMessage``."""
        message = TFMessage()
        for item in transforms:
            slot = message.transforms.add()
            slot.header.stamp.sec = item.header.stamp.sec
            slot.header.stamp.nanosec = item.header.stamp.nanosec
            slot.header.frame_id = item.header.frame_id
            slot.child_frame_id = item.child_frame_id
            slot.transform.translation.x = item.transform.translation.x
            slot.transform.translation.y = item.transform.translation.y
            slot.transform.translation.z = item.transform.translation.z
            slot.transform.rotation.x = item.transform.rotation.x
            slot.transform.rotation.y = item.transform.rotation.y
            slot.transform.rotation.z = item.transform.rotation.z
            slot.transform.rotation.w = item.transform.rotation.w
        return message

    @classmethod
    def encode_clock(cls, stamp: Tuple[int, int]) -> Time:
        """Build simulation time for ``/clock``."""
        message = Time()
        message.sec = int(stamp[0])
        message.nanosec = int(stamp[1])
        return message

    @classmethod
    def encode_pose_stamped(
        cls,
        x: float,
        y: float,
        yaw: float,
        stamp: Tuple[int, int],
        frame_id: str,
    ) -> PoseStamped:
        """Build a planar ``geometry_msgs.PoseStamped``.

        Args:
            x: Position x (m).
            y: Position y (m).
            yaw: Heading (rad).
            stamp: Timestamp.
            frame_id: Frame (often ``map`` for ground truth).

        Returns:
            Populated :class:`PoseStamped`.
        """
        message = PoseStamped()
        cls.set_header(message.header, stamp, frame_id)
        qx, qy, qz, qw = cls.yaw_to_quaternion(yaw)
        message.pose.position.x = float(x)
        message.pose.position.y = float(y)
        message.pose.position.z = 0.0
        message.pose.orientation.x = qx
        message.pose.orientation.y = qy
        message.pose.orientation.z = qz
        message.pose.orientation.w = qw
        return message

    @classmethod
    def encode_camera_fov_marker(
        cls,
        stamp: Tuple[int, int],
        frame_id: str,
        hfov_deg: float,
        vfov_deg: float,
        range_min: float,
        range_max: float,
        *,
        ns: str = "camera_fov",
        marker_id: int = 0,
        rgba: Sequence[float] = (0.1, 0.85, 1.0, 0.85),
        line_width: float = 0.02,
    ) -> Marker:
        """Wireframe pinhole frustum in REP-103 ``camera_link`` (x forward).

        Near/far rectangles plus the four radial edges. Matches the RGBD FoV
        used for ``/camera/depth/points``.
        """
        near = max(1e-3, float(range_min))
        far = max(near + 1e-3, float(range_max))
        half_h = math.tan(0.5 * math.radians(float(hfov_deg)))
        half_v = math.tan(0.5 * math.radians(float(vfov_deg)))

        def corners(depth: float) -> list[tuple[float, float, float]]:
            # camera_link: x forward, y left, z up.
            y = depth * half_h
            z = depth * half_v
            return [
                (depth, y, z),
                (depth, -y, z),
                (depth, -y, -z),
                (depth, y, -z),
            ]

        near_c = corners(near)
        far_c = corners(far)
        # LINE_LIST pairs: near rect, far rect, then near→far spokes.
        edges: list[tuple[tuple[float, float, float], tuple[float, float, float]]] = []
        for ring in (near_c, far_c):
            for i in range(4):
                edges.append((ring[i], ring[(i + 1) % 4]))
        for i in range(4):
            edges.append((near_c[i], far_c[i]))

        message = Marker()
        cls.set_header(message.header, stamp, frame_id)
        message.ns = str(ns)
        message.id = int(marker_id)
        message.type = Marker.LINE_LIST
        message.action = Marker.ADD
        message.pose.orientation.w = 1.0
        message.scale.x = float(line_width)
        message.color.r = float(rgba[0])
        message.color.g = float(rgba[1])
        message.color.b = float(rgba[2])
        message.color.a = float(rgba[3]) if len(rgba) > 3 else 1.0
        message.frame_locked = True
        for start, end in edges:
            for xyz in (start, end):
                point = message.points.add()
                point.x, point.y, point.z = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        return message

    @classmethod
    def encode_line_list_marker(
        cls,
        stamp: Tuple[int, int],
        frame_id: str,
        points: np.ndarray,
        *,
        ns: str = "camera_fov",
        marker_id: int = 0,
        rgba: Sequence[float] = (0.1, 0.85, 1.0, 0.85),
        line_width: float = 0.02,
    ) -> Marker:
        """LINE_LIST marker from packed start/end XYZ rows (already in ``frame_id``)."""
        array = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        message = Marker()
        cls.set_header(message.header, stamp, frame_id)
        message.ns = str(ns)
        message.id = int(marker_id)
        message.type = Marker.LINE_LIST
        message.action = Marker.ADD
        message.pose.orientation.w = 1.0
        message.scale.x = float(line_width)
        message.color.r = float(rgba[0])
        message.color.g = float(rgba[1])
        message.color.b = float(rgba[2])
        message.color.a = float(rgba[3]) if len(rgba) > 3 else 1.0
        message.frame_locked = True
        for xyz in array:
            point = message.points.add()
            point.x, point.y, point.z = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        return message

    @classmethod
    def encode_occupancy_grid(
        cls,
        grid: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        stamp: Tuple[int, int],
        frame_id: str,
    ) -> OccupancyGrid:
        """Build a ``map_msgs.OccupancyGrid`` (row-major, unknown=-1, occ=100).

        Args:
            grid: ``HxW`` int array.
            resolution: Meters per cell.
            origin_x: World x of cell (0,0) lower-left.
            origin_y: World y of cell (0,0) lower-left.
            stamp: Timestamp.
            frame_id: Usually ``map``.

        Returns:
            Populated :class:`OccupancyGrid`.
        """
        array = np.asarray(grid)
        height, width = array.shape
        message = OccupancyGrid()
        cls.set_header(message.header, stamp, frame_id)
        message.info.map_load_time.sec = int(stamp[0])
        message.info.map_load_time.nanosec = int(stamp[1])
        message.info.resolution = float(resolution)
        message.info.width = int(width)
        message.info.height = int(height)
        message.info.origin.position.x = float(origin_x)
        message.info.origin.position.y = float(origin_y)
        message.info.origin.position.z = 0.0
        message.info.origin.orientation.w = 1.0
        flat = array.reshape(-1).astype(np.int32)
        message.data.extend(int(value) for value in flat.tolist())
        return message

    @staticmethod
    def parse_command_velocity(message: Union[Twist, TwistStamped]) -> Tuple[float, float]:
        """Extract planar velocity commands from ``Twist`` or ``TwistStamped``.

        Args:
            message: Velocity message; also accepts duck-typed objects with ``twist``.

        Returns:
            ``(linear_x, angular_z)``.
        """
        if isinstance(message, TwistStamped):
            twist = message.twist
        elif isinstance(message, Twist):
            twist = message
        else:
            twist = getattr(message, "twist", message)
        return float(twist.linear.x), float(twist.angular.z)

    @classmethod
    def encode_diagnostics(
        cls,
        stamp: Tuple[int, int],
        frame_id: str,
        rows: Sequence[Mapping[str, Any]],
    ) -> Any:
        """Build a ``diagnostic_msgs.DiagnosticArray`` from health rows.

        Args:
            stamp: Timestamp ``(sec, nanosec)``.
            frame_id: Header frame.
            rows: Mappings with ``name``, ``level``, ``message``,
                ``hardware_id`` and a ``values`` mapping.

        Returns:
            Populated :class:`DiagnosticArray`.

        Raises:
            ImportError: automsgs was built without ``diagnostic_msgs``.
        """
        from automsgs.msgs.diagnostic_msgs.diagnostic_array_pb2 import DiagnosticArray
        from automsgs.msgs.diagnostic_msgs.diagnostic_status_pb2 import (
            DiagnosticStatus,
        )
        from automsgs.msgs.diagnostic_msgs.key_value_pb2 import KeyValue

        levels = {
            "OK": DiagnosticStatus.OK,
            "WARN": DiagnosticStatus.WARN,
            "ERROR": DiagnosticStatus.ERROR,
            "STALE": DiagnosticStatus.STALE,
        }
        message = DiagnosticArray()
        cls.set_header(message.header, stamp, frame_id)
        for row in rows:
            status = message.status.add()
            status.level = levels.get(str(row.get("level") or "OK").upper(), DiagnosticStatus.OK)
            status.name = str(row.get("name") or "")
            status.message = str(row.get("message") or "")
            status.hardware_id = str(row.get("hardware_id") or "")
            for key, value in (row.get("values") or {}).items():
                entry = status.values.add()
                entry.key = str(key)
                entry.value = str(value)
        return message
