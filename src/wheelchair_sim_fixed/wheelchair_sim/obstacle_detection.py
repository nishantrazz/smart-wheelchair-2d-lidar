#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class ObstacleDetection(Node):

    def __init__(self):
        super().__init__('obstacle_detection')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Obstacle distance publishers
        self.front_pub = self.create_publisher(
            Float32, '/obstacle/front', 10
        )
        self.left_pub = self.create_publisher(
            Float32, '/obstacle/left', 10
        )
        self.right_pub = self.create_publisher(
            Float32, '/obstacle/right', 10
        )
        self.rear_pub = self.create_publisher(
            Float32, '/obstacle/rear', 10
        )
        self.fl_pub = self.create_publisher(
            Float32, '/obstacle/front_left', 10
        )
        self.fr_pub = self.create_publisher(
            Float32, '/obstacle/front_right', 10
        )

        self.get_logger().info(
            'Obstacle detection started: front, left, right, rear'
        )
        self.get_logger().info('Waiting for LiDAR data on /scan')

    def get_sector_distance(self, msg, start_angle, end_angle):
        distances = []

        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.degrees(angle)

            # Normalize angle to [-180, 180]
            angle = (angle + 180.0) % 360.0 - 180.0

            if start_angle <= angle <= end_angle:
                if (
                    math.isfinite(distance)
                    and msg.range_min <= distance <= msg.range_max
                ):
                    distances.append(distance)

        if distances:
            return min(distances)

        return None

    def publish_distance(self, publisher, distance):
        msg = Float32()

        # Keep existing behavior for compatibility.
        # No valid returns are reported as maximum range.
        msg.data = 12.0 if distance is None else float(distance)

        publisher.publish(msg)

    def print_distance(self, direction, distance):
        if distance is None:
            self.get_logger().info(
                f'{direction}: No valid LiDAR return in sector'
            )
        else:
            self.get_logger().info(
                f'{direction}: {distance:.2f} m'
            )

    def scan_callback(self, msg):
        front = self.get_sector_distance(msg, -20, 20)
        left = self.get_sector_distance(msg, 45, 135)
        right = self.get_sector_distance(msg, -135, -45)
        rear = self.get_sector_distance(msg, 160, 180)

        # Also cover the negative-angle half of the rear sector.
        rear_negative = self.get_sector_distance(msg, -180, -160)

        rear_candidates = [
            d for d in (rear, rear_negative) if d is not None
        ]
        rear = min(rear_candidates) if rear_candidates else None

        self.publish_distance(self.front_pub, front)
        self.publish_distance(self.left_pub, left)
        self.publish_distance(self.right_pub, right)
        self.publish_distance(self.rear_pub, rear)

        # Optional diagnostics at 1 Hz instead of 10 Hz x 4 lines
        self.get_logger().info(
            f'F={front} L={left} R={right} B={rear}',
            throttle_duration_sec=1.0)

        # Front-left / front-right sectors: the front of the chair swings
        # into these when it rotates about the drive axle.
        fl = self.get_sector_distance(msg, 20, 100)
        fr = self.get_sector_distance(msg, -100, -20)
        self.fl_pub.publish(Float32(data=8.0 if fl is None else float(fl)))
        self.fr_pub.publish(Float32(data=8.0 if fr is None else float(fr)))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetection()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

