#!/usr/bin/env python3
"""Send the robot to a place by name, for example: go_to.py kitchen

Several names make a trip: go_to.py kitchen conference_room dock
"""
import argparse
import signal
import sys

import rclpy

from coffee_robot_navigation.driver import Driver, load_places


def main():
    places = load_places()
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('places', nargs='+', choices=list(places), metavar='place',
                        help=', '.join(places))
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    # We handle Ctrl+C ourselves, so that we can still send the "cancel" message
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    driver = Driver()
    ok = True
    try:
        if not driver.client.wait_for_server(timeout_sec=30):
            sys.exit('Navigation is not running. Start navigation.launch.py first.')
        for name in args.places:
            if driver.go(name):  # returns the problem, if there is one
                ok = False
                break
    except RuntimeError as error:
        print(error)
        ok = False
    except KeyboardInterrupt:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl+C must not stop the cancel
        driver.cancel()
        ok = False
    finally:
        driver.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
