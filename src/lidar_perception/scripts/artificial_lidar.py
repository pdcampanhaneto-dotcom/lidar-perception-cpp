import sys
import numpy as np

from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class ArtificialLidar(Node):

    def __init__(self, path):

        super().__init__("artificial_lidar")

        self.publisher = self.create_publisher(
            PointCloud2,
            "artificialLIDAR",
            qos_profile_sensor_data
        )

        self.points = np.load(path)

        if self.points.ndim != 2 or self.points.shape[1] < 3:
            raise ValueError("Formato invalido da nuvem")

        self.points = np.ascontiguousarray(
            self.points[:, :3],
            dtype=np.float32
        )

        self.timer = self.create_timer(
            0.22,
            self.publish_cloud
        )

        self.get_logger().info(
            f"Nuvem carregada: {len(self.points)} pontos"
        )

    def publish_cloud(self):

        header = Header()

        header.stamp = self.get_clock().now().to_msg()

        header.frame_id = "lidar_frame"

        msg = point_cloud2.create_cloud_xyz32(
            header,
            self.points
        )

        self.publisher.publish(msg)


def main():

    if len(sys.argv) != 2:

        print("Uso: python3 artificial_lidar.py arquivo.npy")

        return

    path = Path(sys.argv[1]).expanduser()

    rclpy.init(args=[])

    node = ArtificialLidar(path)

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()
