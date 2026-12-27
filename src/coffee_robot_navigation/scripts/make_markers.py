#!/usr/bin/env python3
"""Draw the markers listed in markers.yaml, as pictures for printing and for the simulator.

Printing: scale each picture so that the BLACK square is exactly "size" wide, and keep the
white edge around it. The camera cannot find the marker without that edge.
"""
from pathlib import Path

import cv2
import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parent.parent


def main():
    numbers = yaml.safe_load((PACKAGE / 'config/markers.yaml').read_text())['markers']
    family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for number in numbers:
        black = cv2.aruco.generateImageMarker(family, number, 800)
        # The white edge is 1/8 of the black square on every side
        picture = np.pad(black, 100, constant_values=255)
        cv2.imwrite(str(PACKAGE / f'markers/marker_{number}.png'), picture)
    print(f'Drew {len(numbers)} markers in {PACKAGE / "markers"}')
    print('Simulation: now run "ros2 run coffee_robot_sim make_office.py" too')


if __name__ == '__main__':
    main()
