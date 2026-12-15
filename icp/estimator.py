"""Readable standalone form of the released LocBench V2 ICP estimator."""

from collections import deque
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import transform, vector
from .registration import LocalMapICP, make_cloud
from .sensors import RotationCalibration, deskew


class IcpEstimator:
    """Estimate LiDAR motion using a cached local map and an IMU rotation prior.

    The IMU contributes a short-term angular prior after the online LiDAR-to-IMU
    rotation becomes observable. Position always comes from ICP registration.
    Reference odometry and GPS never enter this class.
    """

    def __init__(self, deskew_enabled=False):
        self.deskew_enabled = deskew_enabled
        self.pose = np.eye(4)
        self.velocity = np.zeros(3)
        self.previous_time = None
        self.last_measurement_time = None
        self.last_angular_velocity = np.zeros(3)

        self.calibration = RotationCalibration()
        self.imu_samples = deque(maxlen=2000)
        self.history = []
        self.keyframes = []
        self.rejected = 0
        self.scans = 0

        self.map_signature = None
        self.map_anchor = None
        self.map_backend = None

    def add_imu(self, stamp, angular_velocity, acceleration):
        """Append one finite, time-ordered IMU sample to the rolling buffer."""
        angular_velocity = np.asarray(angular_velocity)
        acceleration = np.asarray(acceleration)
        finite = np.isfinite(angular_velocity).all()
        finite &= np.isfinite(acceleration).all()
        ordered = not self.imu_samples or stamp > self.imu_samples[-1][0]
        if finite and ordered:
            self.imu_samples.append((stamp, angular_velocity, acceleration))

    def integrated_rotation(self, start, end):
        """Integrate gyroscope samples on SO(3) over the requested interval."""
        samples = [
            sample
            for sample in self.imu_samples
            if start - 0.04 <= sample[0] <= end
        ]
        if len(samples) < 2 or end - samples[-1][0] > 0.05:
            return np.zeros(3), False

        rotation = np.eye(3)
        covered_time = 0.0
        for first, second in zip(samples[:-1], samples[1:]):
            dt = min(second[0], end) - max(first[0], start)
            if 0 < dt <= 0.05:
                mean_omega = 0.5 * (first[1] + second[1])
                rotation = rotation @ Rotation.from_rotvec(
                    mean_omega * dt
                ).as_matrix()
                covered_time += dt

        increment = Rotation.from_matrix(rotation).as_rotvec()
        sufficiently_covered = covered_time >= 0.8 * (end - start)
        return increment, sufficiently_covered

    def _select_local_map(self):
        """Build or reuse a map from the eight most recent keyframes."""
        selected = tuple(range(max(0, len(self.keyframes) - 8), len(self.keyframes)))
        if selected != self.map_signature:
            self.map_anchor = self.keyframes[selected[-1]]['pose'].copy()
            anchor_inverse = np.linalg.inv(self.map_anchor)
            points = np.vstack([
                transform(
                    anchor_inverse @ self.keyframes[index]['pose'],
                    self.keyframes[index]['points'],
                )
                for index in selected
            ])
            downsampled = np.asarray(make_cloud(points, 0.3).points)
            self.map_backend = LocalMapICP(downsampled)
            self.map_signature = selected
        return self.map_backend, self.map_anchor

    def process(self, stamp, points, point_times=None):
        """Process one scan and return its causal state, or reject it safely."""
        started = time.perf_counter()
        self.scans += 1

        points = np.asarray(points)
        ranges = np.linalg.norm(points, axis=1)
        usable = np.isfinite(points).all(axis=1)
        usable &= (ranges > 2.0) & (ranges < 60.0)
        points = points[usable]
        times = point_times[usable] if point_times is not None else None

        timestamps_are_ordered = (
            self.previous_time is None or stamp > self.previous_time
        )
        if len(points) < 200 or not timestamps_are_ordered:
            self.rejected += 1
            return None

        dt = 0.1 if self.previous_time is None else stamp - self.previous_time
        imu_increment, imu_available = self.integrated_rotation(stamp - dt, stamp)
        lidar_from_imu = self.calibration.rotation
        imu_aided = imu_available and lidar_from_imu is not None
        angular_velocity = (
            lidar_from_imu @ (imu_increment / dt)
            if imu_aided
            else self.last_angular_velocity.copy()
        )

        if self.deskew_enabled and times is not None and imu_aided:
            body_velocity = self.pose[:3, :3].T @ self.velocity
            points = deskew(points, times, angular_velocity, body_velocity)

        scan = np.asarray(make_cloud(points, 0.3).points)
        if len(scan) < 50:
            self.rejected += 1
            return None

        previous_pose = self.pose.copy()
        predicted_pose = previous_pose.copy()
        horizon = min(dt, 0.5)
        predicted_pose[:3, 3] += self.velocity * horizon
        predicted_pose[:3, :3] = previous_pose[:3, :3] @ Rotation.from_rotvec(
            angular_velocity * horizon
        ).as_matrix()

        accepted = True
        registration = None
        if self.keyframes:
            backend, anchor = self._select_local_map()
            initial = np.linalg.inv(anchor) @ predicted_pose
            registration = backend.align(scan, initial)
            correction = np.linalg.inv(initial) @ registration.transform
            correction_translation = np.linalg.norm(correction[:3, 3])
            correction_rotation = np.linalg.norm(vector(correction)[:3])
            accepted = (
                registration.accepted
                and correction_translation < 3.0
                and correction_rotation < 0.5
            )

            if accepted:
                self.pose = anchor @ registration.transform
                relative = np.linalg.inv(previous_pose) @ self.pose
                if imu_available:
                    lidar_increment = Rotation.from_matrix(
                        relative[:3, :3]
                    ).as_rotvec()
                    self.calibration.add(imu_increment, lidar_increment)
                angular_velocity = Rotation.from_matrix(
                    relative[:3, :3]
                ).as_rotvec() / dt
                measured_velocity = (
                    self.pose[:3, 3] - previous_pose[:3, 3]
                ) / dt
                self.velocity = 0.5 * self.velocity + 0.5 * measured_velocity
            else:
                self.rejected += 1
                self.pose = predicted_pose

        if accepted:
            self.last_measurement_time = stamp

        self.previous_time = stamp
        self.last_angular_velocity = angular_velocity

        should_add_keyframe = not self.keyframes
        if self.keyframes:
            relative = np.linalg.inv(self.keyframes[-1]['pose']) @ self.pose
            should_add_keyframe = (
                np.linalg.norm(relative[:3, 3]) > 2.0
                or np.linalg.norm(vector(relative)[:3]) > 0.15
                or stamp - self.keyframes[-1]['stamp'] > 3.0
            )
        if should_add_keyframe and accepted:
            self.keyframes.append({
                'stamp': stamp,
                'pose': self.pose.copy(),
                'points': scan.copy(),
            })

        record = {
            'stamp': float(stamp),
            'measurement_stamp': float(self.last_measurement_time),
            'pose': self.pose.copy(),
            'velocity': self.velocity.copy(),
            'omega': angular_velocity.copy(),
            'accepted': bool(accepted),
            'imu_aided': bool(imu_aided),
            'fitness': float(registration.fitness if registration else 1.0),
            'rmse': float(registration.rmse if registration else 0.0),
            'processing_s': time.perf_counter() - started,
            'calibration_rotation': (
                None if lidar_from_imu is None else lidar_from_imu.copy()
            ),
        }
        self.history.append(record)
        return record
