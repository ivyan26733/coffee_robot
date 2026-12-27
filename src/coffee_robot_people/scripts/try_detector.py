#!/usr/bin/env python3
"""Try the person detector on your own webcam or on a photo. Nothing is saved or sent.

try_detector.py             webcam, press q to stop
try_detector.py photo.jpg   a photo
try_detector.py --dark      pretend that it is dark (combine with either of them)
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
from ament_index_python.packages import get_package_share_directory

from coffee_robot_people.detector import Detector


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('photo', nargs='?')
    parser.add_argument('--dark', action='store_true')
    args = parser.parse_args()
    model = Path(get_package_share_directory('coffee_robot_people')) / 'models/yolox_tiny.onnx'
    detector = Detector(model, 0.45)
    camera = None if args.photo else cv2.VideoCapture(0)
    while True:
        picture = cv2.imread(args.photo) if args.photo else camera.read()[1]
        if picture is None:
            sys.exit('No picture. Is the file name right, or is another program using the webcam?')
        if args.dark:
            picture = (picture * 0.1).astype('uint8')
        start = time.monotonic()
        people = detector(picture)
        for left, top, right, bottom, sure in people:
            cv2.rectangle(picture, (int(left), int(top)), (int(right), int(bottom)),
                          (0, 140, 255), 2)
            cv2.putText(picture, f'person {sure:.0%}', (int(left), max(int(top) - 6, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 140, 255), 2)
        print(f'{len(people)} people, {(time.monotonic() - start) * 1000:.0f} ms', flush=True)
        cv2.imshow('Person detector (q = quit)', picture)
        if cv2.waitKey(0 if args.photo else 1) & 0xFF == ord('q') or args.photo:
            break


if __name__ == '__main__':
    main()
