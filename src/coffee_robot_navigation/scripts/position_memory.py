#!/usr/bin/env python3
"""Remembers where the robot is, so that it still knows after being switched off and on.

While running, it writes the position to a small file every few seconds. At the next start it
compares the laser with two likely places, the remembered one and the dock, and takes the one
that fits. If neither fits, somebody moved the robot, and go_to.py will search the whole map.
"""
import math
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node

from coffee_robot_navigation.driver import load_places
from coffee_robot_navigation.rescue import Rescue, wrap

GOOD_MATCH = 0.7


def read_memory(path):
    """Return [x, y, yaw], or None if there is no usable file yet."""
    try:
        x, y, yaw = yaml.safe_load(path.read_text())['position']
        return float(x), float(y), float(yaw)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return None


def choose_start(rescue, memory):
    """Decide where we are right after switching on."""
    x, y, degrees = load_places()['dock']
    options = {'the dock': (x, y, math.radians(degrees))}
    if memory:
        options['the remembered place'] = memory
    points = rescue.fresh_scan()
    rescue.believed_pose()  # wait until navigation is ready to receive a position
    scores = {name: rescue.fit(points, *pose) for name, pose in options.items()}
    best = max(scores, key=scores.get)
    if scores[best] < GOOD_MATCH:
        print('I am neither at the dock nor where I was switched off.', flush=True)
        return
    x, y, yaw = options[best]
    print(f'I am at {best}: ({x:.2f}, {y:.2f}), laser match {scores[best]:.0%}', flush=True)
    rescue.set_position(x, y, yaw)


def main():
    rclpy.init()
    node = Node('position_memory')
    path = Path(node.declare_parameter(
        'file', '~/.ros/coffee_robot_position.yaml').value).expanduser()
    rescue = Rescue(node)
    try:
        saved = read_memory(path)
        choose_start(rescue, saved)
        while True:
            rescue.spin(3)
            points = rescue.fresh_scan()
            x, y, yaw = rescue.believed_pose()
            moved = (saved is None or math.hypot(x - saved[0], y - saved[1]) > 0.05
                     or abs(wrap(yaw - saved[2])) > 0.05)
            # Never remember a position that the laser disagrees with
            if moved and rescue.fit(points, x, y, yaw) > 0.6:
                saved = (x, y, yaw)
                path.parent.mkdir(parents=True, exist_ok=True)
                # Write a new file and swap it in, so losing power never leaves half a file
                new = path.with_suffix('.new')
                new.write_text(yaml.safe_dump({'position': [round(float(v), 3) for v in saved]}))
                new.replace(path)
    except RuntimeError as error:
        print(error)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
