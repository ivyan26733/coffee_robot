#!/usr/bin/env python3
"""Drive once around the office and into every room, so SLAM can draw the map.

You can do the same with the keyboard; this gives a repeatable drive. It keeps to the middle
of corridors and doors by measuring both sides with the LiDAR, and stops if something is in
the way. It cannot drive around obstacles. That is what navigation.launch.py is for.

Position comes from the map SLAM is drawing. Wheels + gyro alone drift by more than half a
metre on a drive this long, which is too much for a 1 m wide door.
"""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

# x, y in floor plan coordinates. Every leg runs straight along x or y.
# The last points repeat the start, so SLAM can recognise the place and close the loop.
ROUTE = [
    (5, 1), (5, 4.5), (5, 1),                                         # kitchen
    (10.5, 1), (10.5, 4.5), (10.5, 1),                                # cabin A
    (14.5, 1), (14.5, 6.1), (14.5, 3.2), (20.5, 3.2), (14.5, 3.2), (14.5, 1),  # workspace
    (23, 1), (23, 13),                                                # east corridor
    (14.5, 13), (14.5, 7.9), (20.5, 7.9), (20.5, 10.9), (14.5, 10.9), (14.5, 13),  # conference
    (5, 13), (5, 9), (5, 13),                                         # cabin B
    (1, 13), (1, 1), (6, 1)]                                          # back to the start
DOCK = (1.0, 1.0)      # a new SLAM map starts at (0, 0) here, facing along x
SPEED = 0.45           # m/s
WALL_LIMIT = 1.3       # centre only if both sides are closer than this (corridor or door)
STOP_DISTANCE = 0.45   # stop if something straight ahead is closer than this
HALF_WIDTH = 0.28      # half the robot's width plus a little margin


def wrap(angle):
    """Keep an angle between -180 and +180 degrees."""
    return math.atan2(math.sin(angle), math.cos(angle))


class Tour(Node):
    def __init__(self):
        super().__init__('auto_tour', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.pose = None
        self.scan_received = False
        self.left = self.right = self.ahead = math.inf
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)

    def update_pose(self):
        """Ask where the robot is on the map that SLAM is drawing."""
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return  # not known yet
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.pose = t.translation.x + DOCK[0], t.translation.y + DOCK[1], yaw

    def on_scan(self, msg):
        """Work out the free distance to the left, to the right and straight ahead."""
        self.scan_received = True
        r = np.array(msg.ranges)  # "inf" means nothing within the 12 m range
        angle = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r)
        x, y = r[ok] * np.cos(angle[ok]), r[ok] * np.sin(angle[ok])  # x ahead, y to the left
        beside = np.abs(x) < 0.4
        self.left = np.min(y[beside & (y > 0)], initial=math.inf)
        self.right = np.min(-y[beside & (y < 0)], initial=math.inf)
        self.ahead = np.min(x[(x > 0) & (np.abs(y) < HALF_WIDTH)], initial=math.inf)

    def send(self, v=0.0, w=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd.publish(msg)

    def step(self):
        """Handle new messages for 0.05 s."""
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        self.update_pose()

    def off_centre(self, off_line):
        """How far we are to the left of the middle, in metres (negative = to the right)."""
        if self.left < WALL_LIMIT and self.right < WALL_LIMIT:
            return (self.right - self.left) / 2
        return off_line  # open space: follow the straight line instead

    def drive_to(self, x, y, from_x, from_y):
        sx, sy, _ = self.pose
        direction = math.atan2(y - from_y, x - from_x)
        c, s = math.cos(direction), math.sin(direction)
        # Allow three times the ideal driving time, plus 20 s for turning
        give_up = time.monotonic() + 3 * math.hypot(x - sx, y - sy) / SPEED + 20

        while abs(wrap(direction - self.pose[2])) > 0.05:  # first turn on the spot
            turn = wrap(direction - self.pose[2])
            self.send(0.0, math.copysign(min(0.8, 1.5 * abs(turn) + 0.05), turn))
            self.step()
            if time.monotonic() > give_up:
                raise RuntimeError('Could not turn')

        while True:
            px, py, yaw = self.pose
            remaining = c * (x - px) + s * (y - py)
            if remaining < 0.05:
                self.send()
                return
            if self.ahead < STOP_DISTANCE:
                raise RuntimeError(f'Something is {self.ahead:.2f} m ahead. Stopped at '
                                   f'({px:.1f}, {py:.1f}). Move it, or use the keyboard.')
            if time.monotonic() > give_up:
                raise RuntimeError(f'Stuck at ({px:.1f}, {py:.1f})')
            # Steer gently back towards the middle: aim at most 0.25 rad (14 degrees) inwards
            offset = self.off_centre(-s * (px - x) + c * (py - y))
            heading = direction - max(-0.25, min(0.25, 0.6 * offset))
            self.send(min(SPEED, 0.8 * remaining + 0.05), 1.5 * wrap(heading - yaw))
            self.step()


def main():
    rclpy.init()
    node = Tour()
    try:
        give_up = time.monotonic() + 60
        while node.pose is None or not node.scan_received:
            node.step()
            if time.monotonic() > give_up:
                sys.exit('No position or LiDAR data. Is mapping.launch.py running?')
        start = DOCK
        for number, (x, y) in enumerate(ROUTE, start=1):
            print(f'Point {number}/{len(ROUTE)}: driving to ({x}, {y})', flush=True)
            node.drive_to(x, y, *start)
            start = x, y
        print('Tour finished. Now save the map: ros2 run coffee_robot_navigation save_map.py')
    except RuntimeError as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send()  # stop the robot
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
