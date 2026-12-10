#!/usr/bin/env python3

from pathlib import Path

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class ArtificialFramingLidar(Node):

    def __init__(self):
        super().__init__('artificial_framing_lidar')

        self.declare_parameter(
            'data_dir',
            str(Path.home() / 'eracing/ros2_ws/data/cones')
        )

        self.declare_parameter('period', 2.0)
        self.declare_parameter('loop', True)

        data_dir = self.get_parameter('data_dir').value
        period = self.get_parameter('period').value
        self.loop = self.get_parameter('loop').value

        self.files = sorted(Path(data_dir).glob('*.npy'))
        self.index = 0

        if not self.files:
            raise RuntimeError('Nenhuma nuvem encontrada.')

        self.publisher = self.create_publisher(
            PointCloud2,
            'framingLIDAR',
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE
            )
        )

        self.timer = self.create_timer(
            period,
            self.publish_cloud
        )

        self.get_logger().info(
            f'Nuvens encontradas: {len(self.files)}'
        )

    def publish_cloud(self):

        if self.index >= len(self.files):
            if self.loop:
                self.index = 0
            else:
                self.timer.cancel()
                return

        file = self.files[self.index]

        points = np.load(file)
        points = np.ascontiguousarray(
            points[:, :3], dtype=np.float32
        )

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'lidar_frame'

        msg = point_cloud2.create_cloud_xyz32(
            header, points
        )

        self.publisher.publish(msg)

        self.get_logger().info(
            f'[{self.index + 1}/{len(self.files)}] '
            f'{file.name} | Pontos: {len(points)}'
        )

        self.index += 1


def main():
    rclpy.init()
    node = ArtificialFramingLidar()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
