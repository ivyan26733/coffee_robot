#!/usr/bin/env python3
"""Compare the robot's saved map with the real floor plan (office_layout.yaml).

Only possible in simulation, where we know the true walls. It answers two questions:
  1. Are the walls the robot drew in the right place?
  2. Did it miss any walls?
"""
import argparse
from pathlib import Path

import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[2]  # the src folder


def read_map(yaml_file):
    """Return the map picture, metres per pixel, and the position of its bottom-left corner."""
    info = yaml.safe_load(yaml_file.read_text())
    data = (yaml_file.parent / info['image']).read_bytes()
    # A PGM file is a short text header (type, width, height, max value), then the pixels
    fields, position = [], 0
    while len(fields) < 4:
        end = data.index(b'\n', position)
        line = data[position:end].split(b'#')[0]
        fields += line.split()
        position = end + 1
    width, height = int(fields[1]), int(fields[2])
    pixels = np.frombuffer(data, np.uint8, width * height, position).reshape(height, width)
    return pixels, info['resolution'], info['origin']


def distance_to_box(points, box):
    """Distance from each point to the nearest side of a box (x1, y1, x2, y2)."""
    x, y = points[:, 0], points[:, 1]
    x1, y1, x2, y2 = box
    outside = np.hypot(np.maximum.reduce([x1 - x, x - x2, np.zeros_like(x)]),
                       np.maximum.reduce([y1 - y, y - y2, np.zeros_like(y)]))
    inside = np.minimum.reduce([x - x1, x2 - x, y - y1, y2 - y])
    return np.where(outside > 0, outside, inside)


def seen(points, walls, reach=0.15):
    """Which points have a drawn wall within reach?"""
    return np.array([np.min(np.hypot(*(walls - p).T)) < reach for p in points])


def along(x1, y1, x2, y2):
    """Points every 10 cm along a line."""
    n = max(2, int(np.hypot(x2 - x1, y2 - y1) / 0.1))
    return np.column_stack([np.linspace(x1, x2, n), np.linspace(y1, y2, n)])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('map', type=Path, nargs='?',
                        default=PROJECT / 'coffee_robot_navigation/maps/office.yaml')
    parser.add_argument('--layout', type=Path,
                        default=PROJECT / 'coffee_robot_sim/config/office_layout.yaml')
    args = parser.parse_args()
    layout = yaml.safe_load(args.layout.read_text())
    pixels, size, origin = read_map(args.map)

    # Dark pixels are walls. Row 0 is the TOP of the picture, so flip y.
    rows, columns = np.nonzero(pixels < 90)
    walls = np.column_stack([origin[0] + (columns + 0.5) * size,
                             origin[1] + (pixels.shape[0] - rows - 0.5) * size])

    # The true position of everything the LiDAR can see
    t = layout['wall_thickness'] / 2
    boxes = [(min(a, c) - t, min(b, d) - t, max(a, c) + t, max(b, d) + t)
             for a, b, c, d in layout['walls']]
    boxes += [(x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2)
              for x, y, sx, sy, _ in layout['furniture'].values()]
    error = np.min([distance_to_box(walls, box) for box in boxes], axis=0)

    print(f'Map: {pixels.shape[1] * size:.1f} x {pixels.shape[0] * size:.1f} m, '
          f'{len(walls)} wall squares of {size * 100:.0f} cm')
    print(f'Wall position error: typical {np.median(error) * 100:.1f} cm, '
          f'95% within {np.percentile(error, 95) * 100:.1f} cm, '
          f'worst {error.max() * 100:.1f} cm')

    # Only the walls that face the corridor; closed rooms are partly hidden from it
    w, h = 24, 14
    outside = [(t, t, w - t, t), (w - t, t, w - t, h - t),
               (w - t, h - t, t, h - t), (t, h - t, t, t)]
    points = np.vstack([along(*line) for line in outside])
    print(f'Outside walls found: {seen(points, walls).mean() * 100:.0f}%')
    points = np.vstack([along(*line)[3:-3] for line in layout['glass']])
    print(f'Glass wall found: {seen(points, walls).mean() * 100:.0f}% '
          '(expected about 0: the LiDAR cannot see glass)')


if __name__ == '__main__':
    main()
