#!/usr/bin/env python3
"""Turn zones.yaml into three extra map layers: "glass", "private" (rooms) and "speed".

Why separate layers? The robot finds its position by comparing the LiDAR with the main map.
If glass were drawn there, the robot would expect to see a wall that the LiDAR never
reports, and get confused. The extra layers are used only for planning and speed.
"""
import argparse
from pathlib import Path

import numpy as np
import yaml

from check_map import read_map

PACKAGE = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('map', type=Path, nargs='?', default=PACKAGE / 'maps/office.yaml')
    parser.add_argument('--zones', type=Path, default=PACKAGE / 'config/zones.yaml')
    args = parser.parse_args()
    zones = yaml.safe_load(args.zones.read_text())
    pixels, size, origin = read_map(args.map)
    height, width = pixels.shape

    def paint(layer, x1, y1, x2, y2, colour):
        """Fill a rectangle given in metres. Row 0 is the top of the picture, so flip y."""
        c1, c2 = int((x1 - origin[0]) / size), int(np.ceil((x2 - origin[0]) / size))
        r1 = height - int(np.ceil((y2 - origin[1]) / size))
        r2 = height - int((y1 - origin[1]) / size)
        if c1 >= width or r1 >= height or c2 <= 0 or r2 <= 0:
            raise SystemExit(f'Zone at ({x1}, {y1}) is outside the map')
        layer[max(r1, 0):r2, max(c1, 0):c2] = colour

    def save(layer, kind, **settings):
        name = f'{args.map.stem}_{kind}'
        (args.map.parent / f'{name}.pgm').write_bytes(
            f'P5\n{width} {height}\n255\n'.encode() + layer.tobytes())
        info = {**yaml.safe_load(args.map.read_text()), 'image': f'{name}.pgm', **settings}
        (args.map.parent / f'{name}.yaml').write_text(yaml.safe_dump(info, sort_keys=False))

    glass = np.full((height, width), 255, np.uint8)  # white = allowed
    m = zones['glass_margin']
    for x1, y1, x2, y2 in zones['glass']:
        paint(glass, min(x1, x2) - m, min(y1, y2) - m, max(x1, x2) + m, max(y1, y2) + m, 0)
    save(glass, 'glass')

    # Private rooms are a separate layer, because it can be switched off when the robot must
    # drive out of a room (see rescue.py). Glass is never allowed.
    private = np.full((height, width), 255, np.uint8)
    for x1, y1, x2, y2 in zones['private']:
        paint(private, x1, y1, x2, y2, 0)
    save(private, 'private')

    # In the speed layer, darker means slower. White = no limit.
    speed = np.full((height, width), 255, np.uint8)
    grey = round(255 * zones['slow_percent'] / 100)
    for x, y, sx, sy in zones['slow']:
        paint(speed, x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, grey)
    # "scale" keeps the shades of grey; normal maps are only black, white or unknown
    save(speed, 'speed', mode='scale', free_thresh=0.0, occupied_thresh=1.0)
    print(f'Marked {len(zones["glass"])} glass wall(s), {len(zones["private"])} private area(s) '
          f'and {len(zones["slow"])} slow zone(s)')


if __name__ == '__main__':
    main()
