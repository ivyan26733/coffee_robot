#!/usr/bin/env python3
"""Put an obstacle in the office, or take it away, while the simulation runs.

obstacle.py add 12 1              a box 0.5 m wide and 0.8 m high at x=12, y=1
obstacle.py add 12 1 --kind bag   a low bag that the LiDAR cannot see (depth camera only)
obstacle.py add 12 1 --kind wall  a barrier across the whole corridor (north or south side)
obstacle.py remove                remove it again
"""
import argparse
import os
import subprocess
import sys

# Our Gazebo uses its own private channel (see sim.launch.py)
os.environ.setdefault('GZ_PARTITION', 'coffee_robot')
SIZES = {'box': (0.5, 0.5, 0.8), 'bag': (0.4, 0.4, 0.13), 'wall': (0.2, 1.9, 0.8)}


def gz(service, request_type, request):
    result = subprocess.run(
        ['gz', 'service', '-s', f'/world/office/{service}', '--reqtype', request_type,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request],
        capture_output=True, text=True)
    return 'data: true' in result.stdout


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['add', 'remove'])
    parser.add_argument('x', type=float, nargs='?')
    parser.add_argument('y', type=float, nargs='?')
    parser.add_argument('--kind', choices=SIZES, default='box')
    parser.add_argument('--name', default='obstacle', help='needed only for several obstacles')
    args = parser.parse_args()

    if args.action == 'remove':
        ok = gz('remove', 'gz.msgs.Entity', f'name: "{args.name}" type: MODEL')
    else:
        if args.x is None or args.y is None:
            parser.error('add needs x and y')
        sx, sy, sz = SIZES[args.kind]
        shape = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        model = (f'<sdf version="1.10"><model name="{args.name}"><static>true</static>'
                 f'<pose>{args.x} {args.y} {sz / 2} 0 0 0</pose><link name="link">'
                 f'<collision name="c">{shape}</collision><visual name="v">{shape}<material>'
                 '<ambient>0.8 0.3 0.1 1</ambient><diffuse>0.8 0.3 0.1 1</diffuse>'
                 '</material></visual></link></model></sdf>')
        ok = gz('create', 'gz.msgs.EntityFactory', "sdf: '" + model + "'")
    if not ok:
        sys.exit('Gazebo did not answer. Is the office simulation running?')
    print('Done')


if __name__ == '__main__':
    main()
