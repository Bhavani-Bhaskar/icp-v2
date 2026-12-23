"""ROS 2 adapter for the isolated ICP estimator."""

import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2

from .data import stamp
from .estimator import IcpEstimator
from .paths import default_config


class IcpNode(Node):
    """Subscribe to raw LiDAR/IMU data and publish causal ICP odometry."""

    def __init__(self, config):
        super().__init__('icp_localization')
        self.config = config
        self.estimator = IcpEstimator(config.get('deskew', False))
        self.clock_offsets = []
        self.clock_offset = None
        self.latest_state = None
        self.child_frame = 'laser_link'
        self.imu_messages = 0
        self.scan_messages = 0
        self.valid_states = 0
        self.published_messages = 0
        self._waiting_for_sim_time_logged = False
        self._waiting_for_state_logged = False
        self._last_stale_log = 0.0

        self.create_subscription(
            Imu, config['imu_topic'], self.on_imu, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2,
            config['lidar_topic'],
            self.on_scan,
            qos_profile_sensor_data,
        )
        self.publisher = self.create_publisher(
            Odometry, config['predicted_topic'], 10
        )
        self.create_timer(1.0 / config['output_hz'], self.publish_odometry)

        use_sim_time = (
            self.get_parameter('use_sim_time').value
            if self.has_parameter('use_sim_time')
            else 'unknown'
        )
        self.get_logger().info(
            'ICP node ready: '
            f"LiDAR={config['lidar_topic']}, IMU={config['imu_topic']}, "
            f"output={config['predicted_topic']}, "
            f"output_hz={config['output_hz']}, "
            f"deskew={config.get('deskew', False)}, "
            f'use_sim_time={use_sim_time}'
        )
        self.get_logger().info(
            'Waiting for LiDAR and IMU messages; '
            'the bag must publish /clock when use_sim_time is true.'
        )

    def on_imu(self, message):
        """Clock-align and forward one IMU sample."""
        self.imu_messages += 1
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < 1e6:
            if not self._waiting_for_sim_time_logged:
                self.get_logger().warn(
                    'IMU received but ROS time is not active yet; '
                    'waiting for /clock.'
                )
                self._waiting_for_sim_time_logged = True
            return
        if self.imu_messages == 1:
            self.get_logger().info(
                f'First IMU received: stamp={stamp(message):.3f}s'
            )
        if self.clock_offset is None:
            self.clock_offsets.append(now - stamp(message))
            if len(self.clock_offsets) >= 20:
                self.clock_offset = float(np.median(self.clock_offsets))
                self.get_logger().info(
                    'IMU clock alignment ready after 20 samples: '
                    f'offset={self.clock_offset:.6f}s'
                )
            return

        gyro = message.angular_velocity
        acceleration = message.linear_acceleration
        self.estimator.add_imu(
            stamp(message) + self.clock_offset,
            [gyro.x, gyro.y, gyro.z],
            [acceleration.x, acceleration.y, acceleration.z],
        )

    def on_scan(self, message):
        """Convert and process one PointCloud2 scan."""
        self.scan_messages += 1
        available_fields = [field.name for field in message.fields]
        fields = ['x', 'y', 'z']
        if 'time' in available_fields:
            fields.append('time')
        cloud = point_cloud2.read_points(
            message, field_names=fields, skip_nans=False
        )
        values = np.column_stack([
            cloud[field].reshape(-1) for field in fields
        ])
        if self.scan_messages == 1:
            self.get_logger().info(
                f'First LiDAR scan received: stamp={stamp(message):.3f}s, '
                f'points={len(values)}, fields={fields}'
            )
        point_times = values[:, 3] if len(fields) == 4 else None
        state = self.estimator.process(
            stamp(message), values[:, :3], point_times
        )
        if state is not None:
            self.latest_state = state
            self.child_frame = message.header.frame_id
            self.valid_states += 1
            if self.valid_states == 1:
                self.get_logger().info(
                    'First ICP state produced: '
                    f"accepted={state['accepted']}, "
                    f"processing={state['processing_s'] * 1000:.1f}ms"
                )
            elif self.valid_states % 25 == 0:
                position = state['pose'][:3, 3]
                self.get_logger().info(
                    'ICP progress: '
                    f'LiDAR={self.scan_messages}, valid={self.valid_states}, '
                    f'rejected={self.estimator.rejected}, '
                    f'keyframes={len(self.estimator.keyframes)}, '
                    f'pose=({position[0]:.2f}, {position[1]:.2f}, '
                    f'{position[2]:.2f}), '
                    f'processing={state["processing_s"] * 1000:.1f}ms'
                )
        elif self.scan_messages <= 3 or self.scan_messages % 100 == 0:
            self.get_logger().info(
                'LiDAR scan received but ICP did not produce a state: '
                f'scan={self.scan_messages}, '
                f'estimator_rejected={self.estimator.rejected}'
            )

    def publish_odometry(self):
        """Publish a bounded prediction from the newest estimator state."""
        if self.latest_state is None:
            if not self._waiting_for_state_logged:
                self.get_logger().info(
                    'Odometry timer is running; waiting for the first '
                    'valid ICP state.'
                )
                self._waiting_for_state_logged = True
            return

        now = self.get_clock().now()
        now_seconds = now.nanoseconds * 1e-9
        state_age = now_seconds - self.latest_state['stamp']
        measurement_age = now_seconds - self.latest_state['measurement_stamp']
        maximum_age = self.config['maximum_state_age_s']
        if not 0 <= state_age <= maximum_age or measurement_age > maximum_age:
            now_wall = time.monotonic()
            if now_wall - self._last_stale_log >= 5.0:
                self.get_logger().warn(
                    'ICP state is too old to publish: '
                    f'state_age={state_age:.3f}s, '
                    f'measurement_age={measurement_age:.3f}s, '
                    f'maximum={maximum_age:.3f}s'
                )
                self._last_stale_log = now_wall
            return

        state = self.latest_state
        pose = state['pose'].copy()
        pose[:3, 3] += state['velocity'] * state_age
        pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(
            state['omega'] * state_age
        ).as_matrix()

        message = Odometry()
        message.header.stamp = now.to_msg()
        message.header.frame_id = 'icp_origin'
        message.child_frame_id = self.child_frame
        position = message.pose.pose.position
        position.x, position.y, position.z = map(float, pose[:3, 3])
        orientation = message.pose.pose.orientation
        quaternion = Rotation.from_matrix(pose[:3, :3]).as_quat()
        orientation.x, orientation.y, orientation.z, orientation.w = map(
            float, quaternion
        )
        linear = message.twist.twist.linear
        linear.x, linear.y, linear.z = map(
            float, pose[:3, :3].T @ state['velocity']
        )
        angular = message.twist.twist.angular
        angular.x, angular.y, angular.z = map(float, state['omega'])
        # Covariance is unknown; zero-filled fields are not zero uncertainty.
        self.publisher.publish(message)
        self.published_messages += 1
        if self.published_messages == 1 or self.published_messages % 60 == 0:
            self.get_logger().info(
                f'Published {self.config["predicted_topic"]}: '
                f'count={self.published_messages}, '
                f'pose=({position.x:.2f}, {position.y:.2f}, {position.z:.2f}), '
                f'state_age={state_age:.3f}s'
            )

    def log_summary(self):
        """Report callback and estimator counts before shutdown."""
        summary = (
            'ICP node summary: '
            f'IMU={self.imu_messages}, LiDAR={self.scan_messages}, '
            f'valid_states={self.valid_states}, '
            f'estimator_rejected={self.estimator.rejected}, '
            f'keyframes={len(self.estimator.keyframes)}, '
            f'odom_published={self.published_messages}'
        )
        if rclpy.ok():
            try:
                self.get_logger().info(summary)
                return
            except Exception:
                pass
        print(f'[icp_localization] {summary}', flush=True)


def main():
    """Load configuration and run the live ICP node."""
    parser = argparse.ArgumentParser(description='LocBench V2 live ICP node')
    parser.add_argument('--config', default=str(default_config()))
    args, ros_arguments = parser.parse_known_args()
    config = json.loads(Path(args.config).read_text())
    rclpy.init(args=ros_arguments)
    node = IcpNode(config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_summary()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
