#!/usr/bin/env python3
"""Drive a test path, then compare the robot's position estimates with the true pose.

/wheel/odom is wheel counting alone; /odom is wheels and gyro combined by the EKF.
The robot steers only by /odom, as a real robot would. /ground_truth/odom comes
from the physics engine and is used solely to measure the error.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

# Each path is a list of steps: drive some metres, or turn some radians (pi/2 = 90 degrees)
PATHS = {
    'straight': [('drive', 4.0)],
    'square': [('drive', 2.0), ('turn', math.pi / 2)] * 4,
}


def wrap(angle):
    """Keep an angle between -180 and +180 degrees, so 359 degrees becomes -1."""
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_of(msg):
    """Get x, y and heading (yaw) from a message.

    ROS stores rotation as a quaternion (4 numbers); this formula extracts the heading.
    """
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return p.x, p.y, yaw


def relative(start, now):
    """Pose `now` as seen from pose `start`."""
    dx, dy = now[0] - start[0], now[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(now[2] - start[2])


class OdomCheck(Node):
    def __init__(self):
        super().__init__('odom_check', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.odom = self.wheels = self.truth = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Odometry, '/wheel/odom', self._on_wheels, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_truth, 10)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)

    # ROS calls these whenever a new position message arrives; we keep the latest
    def _on_odom(self, msg):
        self.odom = pose_of(msg)

    def _on_wheels(self, msg):
        self.wheels = pose_of(msg)

    def _on_truth(self, msg):
        self.truth = pose_of(msg)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def send(self, v=0.0, w=0.0):
        """Send one command: v = forward speed (m/s), w = turning speed (rad/s)."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.cmd.publish(msg)

    def hold(self, seconds):
        """Stand still for a while so the robot settles before we measure."""
        end = self.now() + seconds
        while self.now() < end:
            self.send()
            rclpy.spin_once(self, timeout_sec=0.05)

    def segment(self, kind, amount):
        """Do one step of the path, slowing down as the target gets close."""
        start, last_yaw, turned = self.odom, self.odom[2], 0.0
        deadline = self.now() + 60
        while self.now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            x, _, _ = relative(start, self.odom)
            turned += wrap(self.odom[2] - last_yaw)
            last_yaw = self.odom[2]
            if kind == 'drive':
                left = amount - x
                if left < 0.005:
                    break
                # The second value steers back if the robot drifts off its heading
                self.send(min(0.4, 0.8 * left + 0.02), -1.5 * turned)
            else:
                left = amount - turned
                if left < 0.005:
                    break
                self.send(0.0, min(0.8, 1.2 * left + 0.03))
        else:
            raise TimeoutError(f'{kind} segment did not finish in 60 s')
        self.hold(1.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', choices=PATHS, nargs='?', default='square')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = OdomCheck()
    try:
        # Wait up to 30 real seconds for all three positions to arrive
        give_up = time.monotonic() + 30
        while time.monotonic() < give_up:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.odom and node.wheels and node.truth and node.now() > 0:
                break
        else:
            sys.exit('Missing /odom, /wheel/odom or /ground_truth/odom. Is the simulation running?')
        node.hold(1.0)
        # Remember the start, drive the path, then compare the estimates of the end
        odom0, wheels0, truth0 = node.odom, node.wheels, node.truth
        for kind, amount in PATHS[args.path]:
            node.segment(kind, amount)
        truth = relative(truth0, node.truth)
        estimates = (('Wheels only', relative(wheels0, node.wheels)),
                     ('Wheels + gyro', relative(odom0, node.odom)))
        length = sum(a for k, a in PATHS[args.path] if k == 'drive')
        print(f'\nPath: {args.path}, {length:.0f} m')
        print(f'  {"Truth":14} x={truth[0]:+.3f} m  y={truth[1]:+.3f} m  '
              f'yaw={math.degrees(truth[2]):+.2f} deg')
        for name, p in estimates:
            error = math.hypot(p[0] - truth[0], p[1] - truth[1])
            print(f'  {name:14} x={p[0]:+.3f} m  y={p[1]:+.3f} m  '
                  f'yaw={math.degrees(p[2]):+.2f} deg  ->  off by {error * 100:.1f} cm, '
                  f'{math.degrees(wrap(p[2] - truth[2])):+.2f} deg')
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
