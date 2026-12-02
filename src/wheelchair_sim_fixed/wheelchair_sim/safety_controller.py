#!/usr/bin/env python3
"""Last-line safety filter between Nav2 (/cmd_vel_nav) and the wheelchair (/cmd_vel_safe).

Changes vs. the original:
  * Runs on SIM time (use_sim_time) so a slow Gazebo (RTF < 1) is not mistaken
    for a dead sensor / dead command.
  * Linear speed is scaled down smoothly inside a slow zone instead of
    switching from full speed to zero (hard stops made Nav2 report
    "failed to make progress" and abort long routes).
  * Turning is checked against the FRONT-left / FRONT-right sectors, because
    the chair pivots about the rear drive axle and its nose sweeps sideways.
  * Thresholds are ROS parameters.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


class SafetyController(Node):

    def __init__(self):
        super().__init__('safety_controller')

        # distances are measured from the LiDAR (0.45 m ahead of the axle)
        self.declare_parameter('front_stop', 0.38)
        self.declare_parameter('front_slow', 0.90)
        self.declare_parameter('rear_stop', 0.38)
        self.declare_parameter('turn_stop', 0.30)
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('command_timeout', 0.5)

        self.front_stop = self.get_parameter('front_stop').value
        self.front_slow = self.get_parameter('front_slow').value
        self.rear_stop = self.get_parameter('rear_stop').value
        self.turn_stop = self.get_parameter('turn_stop').value
        self.sensor_timeout = self.get_parameter('sensor_timeout').value
        self.command_timeout = self.get_parameter('command_timeout').value

        self.dist = {k: None for k in ('front', 'rear', 'fl', 'fr')}
        self.stamp = {k: None for k in self.dist}
        self.last_cmd = Twist()
        self.last_cmd_time = None

        self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_cb, 10)
        for key, topic in (('front', '/obstacle/front'),
                           ('rear', '/obstacle/rear'),
                           ('fl', '/obstacle/front_left'),
                           ('fr', '/obstacle/front_right')):
            self.create_subscription(
                Float32, topic, lambda m, k=key: self.dist_cb(k, m), 10)

        self.pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info('Safety controller started (slow zone + stop zone)')

    def cmd_cb(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def dist_cb(self, key, msg):
        self.dist[key] = float(msg.data)
        self.stamp[key] = self.get_clock().now()

    def age(self, t):
        return float('inf') if t is None else (self.get_clock().now() - t).nanoseconds / 1e9

    def step(self):
        out = Twist()

        if any(self.age(self.stamp[k]) > self.sensor_timeout for k in self.dist):
            self.get_logger().warning('LiDAR data stale - STOP', throttle_duration_sec=2.0)
            self.pub.publish(out)
            return
        if self.last_cmd_time is None or self.age(self.last_cmd_time) > self.command_timeout:
            self.pub.publish(out)
            return
        if not all(math.isfinite(v) and v >= 0.0 for v in self.dist.values()):
            self.pub.publish(out)
            return

        v = self.last_cmd.linear.x
        w = self.last_cmd.angular.z

        if v > 0.0:
            d = self.dist['front']
            if d <= self.front_stop:
                self.get_logger().warning(f'FORWARD BLOCKED ({d:.2f} m)', throttle_duration_sec=1.0)
            elif d < self.front_slow:
                scale = (d - self.front_stop) / (self.front_slow - self.front_stop)
                out.linear.x = v * max(0.2, scale)   # never creep below 20 %
            else:
                out.linear.x = v
        elif v < 0.0:
            if self.dist['rear'] <= self.rear_stop:
                self.get_logger().warning('REVERSE BLOCKED', throttle_duration_sec=1.0)
            else:
                out.linear.x = v

        if w > 0.0:        # turning left: nose swings left
            if self.dist['fl'] <= self.turn_stop:
                self.get_logger().warning('LEFT TURN BLOCKED', throttle_duration_sec=1.0)
            else:
                out.angular.z = w
        elif w < 0.0:      # turning right
            if self.dist['fr'] <= self.turn_stop:
                self.get_logger().warning('RIGHT TURN BLOCKED', throttle_duration_sec=1.0)
            else:
                out.angular.z = w

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
