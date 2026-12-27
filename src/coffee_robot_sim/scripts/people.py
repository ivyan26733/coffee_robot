#!/usr/bin/env python3
"""Put people into the office while the simulation runs.

people.py walk 9 1.5 20 1.5      walks from (9, 1.5) to (20, 1.5) and back, again and again
people.py stand 12 1.6           stands still

Run it several times for several people. Gazebo cannot remove people again: to get rid of them,
restart the simulation.

They are like a film: they do not notice the robot and walk straight through it. So the
robot must be the polite one.
"""
import argparse
import math
import sys
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from obstacle import gz


def moment(second, x, y, direction):
    # 1.0 = height of the hips, which is the middle of this figure
    return (f"<waypoint><time>{second:.2f}</time><pose>{x:.3f} {y:.3f} 1.0 0 0 {direction:.4f}"
            "</pose></waypoint>")


def person(name, x1, y1, x2, y2, speed):
    """Describe a person for Gazebo. The film starts at simulation time 0 and repeats."""
    folder = Path(get_package_share_directory('coffee_robot_sim')) / 'models/person'
    length = math.hypot(x2 - x1, y2 - y1)
    there = math.atan2(y2 - y1, x2 - x1)
    film = 'walk' if length else 'stand'
    if length:
        points, start, steps = '', 0.0, max(int(length / speed / 0.5), 1)
        for (ax, ay, bx, by, way) in ((x1, y1, x2, y2, there), (x2, y2, x1, y1, there + math.pi)):
            # Many points close together, so that Gazebo keeps an even speed
            for i in range(steps + 1):
                share = i / steps
                points += moment(start + share * length / speed,
                                 ax + share * (bx - ax), ay + share * (by - ay), way)
            start += length / speed + 1.0  # one second to turn around
    else:
        points = moment(0, x1, y1, math.pi) + moment(10, x1, y1, math.pi)
    mesh = (folder / f'{film}.dae').resolve()
    return (f"<sdf version='1.10'><actor name='{name}'><skin><filename>{mesh}</filename></skin>"
            f"<animation name='{film}'><filename>{mesh}</filename>"
            f"<interpolate_x>{'true' if length else 'false'}</interpolate_x></animation>"
            "<script><loop>true</loop><auto_start>true</auto_start>"
            f"<trajectory id='0' type='{film}' tension='1'>{points}</trajectory></script>"
            '</actor></sdf>')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['walk', 'stand'])
    parser.add_argument('numbers', type=float, nargs='+')
    parser.add_argument('--speed', type=float, default=1.0, help='metres per second')
    args = parser.parse_args()
    if len(args.numbers) != {'walk': 4, 'stand': 2}[args.action]:
        parser.error('walk needs x y x y, stand needs x y')
    x1, y1 = args.numbers[:2]
    x2, y2 = args.numbers[2:] or (x1, y1)
    name = f'person_{time.time_ns()}'  # every person needs a different name
    ok = gz('create', 'gz.msgs.EntityFactory',
            f'sdf: "{person(name, x1, y1, x2, y2, args.speed)}"')
    if not ok:
        sys.exit('Gazebo did not answer. Is the office simulation running?')
    print('Done')


if __name__ == '__main__':
    main()
