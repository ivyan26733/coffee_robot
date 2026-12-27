#!/usr/bin/env python3
"""Watches for people with the people camera, and lowers the speed limit near them.

It also passes on the speed limits of the slow zones: the lower limit wins. This program only
makes driving more polite. Not hitting anybody is the job of the collision monitor, which
works without AI and without this program.
"""
import math
import time
from pathlib import Path

import message_filters
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from coffee_robot_people.detector import Detector, locate
from coffee_robot_people.speed import allowed_speed
from coffee_robot_people.tracker import Tracker


def to_picture(msg):
    """Turn a ROS picture into a table of numbers. Colours come out as blue, green, red."""
    if msg.encoding == '32FC1':
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, -1)[:, :msg.width]
    if msg.encoding == '16UC1':  # real depth cameras send millimetres
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, -1)[:, :msg.width] / 1e3
    raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding == 'mono8':
        return raw[:, :msg.width]
    picture = raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return picture[:, :, ::-1] if msg.encoding == 'rgb8' else picture


class PeopleWatcher(Node):
    def __init__(self):
        super().__init__('people_watcher')
        package = Path(get_package_share_directory('coffee_robot_people'))
        self.settings = yaml.safe_load((package / 'config/people.yaml').read_text())
        self.detector = Detector(package / 'models/yolox_tiny.onnx', self.settings['confidence'])
        self.tracker = Tracker()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.lens = None
        self.newest = None            # the latest set of pictures, not looked at yet
        self.last_picture = -math.inf
        self.use_infrared = False
        self.zone_share = 1.0         # speed limit of the slow zones, 1.0 = none
        self.people_speed, self.reason = self.settings['blind_speed'], 'no camera yet'
        self.sent = None

        self.create_subscription(CameraInfo, 'people_camera/camera_info', self.on_lens, 1)
        # Colour, infrared and depth must show the same moment
        pictures = [message_filters.Subscriber(self, Image, f'people_camera/{name}',
                                               qos_profile=5)  # "reliable": sent again if lost
                    for name in ('image', 'infrared', 'depth')]
        self.together = message_filters.ApproximateTimeSynchronizer(pictures, 5, 0.05)
        self.together.registerCallback(self.on_pictures)
        self.create_subscription(SpeedLimit, 'speed_limit_zones', self.on_zone, 10)
        self.limit = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.markers = self.create_publisher(MarkerArray, 'people', 1)
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(1 / self.settings['pictures_per_second'], self.look, clock=steady)

    def on_lens(self, msg):
        self.lens = msg.k[0], msg.k[4], msg.k[2], msg.k[5]

    def on_pictures(self, colour, infrared, depth):
        self.newest = colour, infrared, depth
        self.last_picture = time.monotonic()

    def on_zone(self, msg):
        if msg.speed_limit <= 0:
            self.zone_share = 1.0
        elif msg.percentage:
            self.zone_share = msg.speed_limit / 100
        else:
            self.zone_share = msg.speed_limit / self.settings['top_speed']
        self.send_limit()

    def look(self):
        """Look at the newest picture, find people and set the speed."""
        if time.monotonic() - self.last_picture > 1.0:
            self.set_speed(self.settings['blind_speed'], 'no pictures from the people camera')
            return
        if self.newest is None or self.lens is None:
            return
        colour, infrared, depth = self.newest
        self.newest = None
        stamp = Time.from_msg(colour.header.stamp)
        try:
            # We follow people on "odom": unlike the robot, that ground does not move, so
            # our own driving is not mistaken for people walking
            to_ground = self.tf.lookup_transform('odom', colour.header.frame_id, stamp)
            robot = self.tf.lookup_transform('odom', 'base_footprint', stamp)
        except TransformException:
            return
        picture = to_picture(colour)
        brightness = picture[::8, ::8].mean()
        # Two different limits, so that it does not flip back and forth at dusk
        dark = self.settings['dark'] * (1.4 if self.use_infrared else 1.0)
        if (brightness < dark) != self.use_infrared:
            self.use_infrared = not self.use_infrared
            self.get_logger().info('Dark: using infrared' if self.use_infrared
                                   else 'Bright enough: using colour')
        if self.use_infrared:
            picture = to_picture(infrared)

        distances, positions = to_picture(depth), []
        for box in self.detector(picture):
            place = locate(box, distances, *self.lens, self.settings['max_distance'])
            if place:
                positions.append(self.on_ground(place, to_ground.transform))

        # For turning ground positions into positions seen from the robot
        t, q = robot.transform.translation, robot.transform.rotation
        yaw = 2 * math.atan2(q.z, q.w)
        turn = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])

        def in_view(position):
            x, y = turn @ (position - (t.x, t.y))
            # The camera is 0.2 m in front of our centre. It sees 0.75 rad to each side, but a
            # person at the edge is cut off, so do not count on finding them there.
            return x > 0.7 and abs(math.atan2(y, x - 0.2)) < 0.55

        people = self.tracker.update(positions, stamp.nanoseconds / 1e9, in_view)
        seen = [(turn @ (p.position - (t.x, t.y)), turn @ p.velocity) for p in people]
        self.set_speed(*allowed_speed(seen, self.settings))
        self.show(people, colour.header.stamp)

    @staticmethod
    def on_ground(place, transform):
        """From "seen from the camera" to x, y on the ground."""
        q, t = transform.rotation, transform.translation
        axis, place = np.array([q.x, q.y, q.z]), np.array(place)
        moved = place + 2 * np.cross(axis, np.cross(axis, place) + q.w * place)
        return moved[:2] + (t.x, t.y)

    def set_speed(self, speed, reason):
        # Print only real changes: somebody appears, leaves, or does something else
        def kind(text):
            return text and text.split(', ')[-1]
        if kind(reason) != kind(self.reason):
            self.get_logger().info(f'{reason}: at most {speed:.2f} m/s' if reason
                                   else 'Nobody near: normal speed')
        self.people_speed, self.reason = speed, reason
        self.send_limit()

    def send_limit(self):
        percent = 100 * min(self.people_speed / self.settings['top_speed'], self.zone_share)
        now = time.monotonic()
        # Repeat it every second, in case navigation was restarted
        if self.sent and abs(self.sent[0] - percent) < 2 and now - self.sent[1] < 1:
            return
        self.sent = percent, now
        msg = SpeedLimit(percentage=True)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.speed_limit = 0.0 if percent > 99 else percent  # 0 means "no limit"
        self.limit.publish(msg)

    def show(self, people, stamp):
        """Draw the people in RViz: a pillar, and an arrow to where they will be in 1 second."""
        drawing = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for person in people:
            for kind in (Marker.CYLINDER, Marker.ARROW):
                m = Marker(ns=str(kind), id=person.number, type=kind)
                m.header.frame_id, m.header.stamp = 'odom', stamp
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.45, 0.1, 0.8
                x, y = map(float, person.position)
                vx, vy = map(float, person.velocity)
                if kind == Marker.CYLINDER:
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.85
                    m.scale.x = m.scale.y = 0.4
                    m.scale.z = 1.7
                else:
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.1
                    angle, length = math.atan2(vy, vx), math.hypot(vx, vy)
                    m.pose.orientation.z = math.sin(angle / 2)
                    m.pose.orientation.w = math.cos(angle / 2)
                    m.scale.x, m.scale.y, m.scale.z = max(length, 0.01), 0.12, 0.12
                drawing.markers.append(m)
        self.markers.publish(drawing)


def main():
    rclpy.init()
    try:
        rclpy.spin(PeopleWatcher())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
