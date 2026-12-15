"""ROS 2 adapter for the isolated ICP estimator."""

import argparse
import json
from pathlib import Path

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

    def on_imu(self, message):
        """Clock-align and forward one IMU sample."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < 1e6:
            return
        if self.clock_offset is None:
            self.clock_offsets.append(now - stamp(message))
            if len(self.clock_offsets) >= 20:
                self.clock_offset = float(np.median(self.clock_offsets))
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
        point_times = values[:, 3] if len(fields) == 4 else None
        state = self.estimator.process(
            stamp(message), values[:, :3], point_times
        )
        if state is not None:
            self.latest_state = state
            self.child_frame = message.header.frame_id

    def publish_odometry(self):
        """Publish a bounded prediction from the newest estimator state."""
        if self.latest_state is None:
            return

        now = self.get_clock().now()
        now_seconds = now.nanoseconds * 1e-9
        state_age = now_seconds - self.latest_state['stamp']
        measurement_age = now_seconds - self.latest_state['measurement_stamp']
        maximum_age = self.config['maximum_state_age_s']
        if not 0 <= state_age <= maximum_age or measurement_age > maximum_age:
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
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
