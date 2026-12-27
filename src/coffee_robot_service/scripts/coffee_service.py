#!/usr/bin/env python3
"""Runs the coffee service: the web page in the background, the robot in the foreground."""
import threading
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory

from coffee_robot_navigation.driver import Driver, load_places
from coffee_robot_service.store import Store
from coffee_robot_service.web import make_server
from coffee_robot_service.worker import Worker


def main():
    rclpy.init()
    driver = Driver('coffee_service')
    host = driver.declare_parameter('host', '127.0.0.1').value
    port = driver.declare_parameter('port', 8080).value
    database = Path(driver.declare_parameter(
        'database', '~/.ros/coffee_orders.db').value).expanduser()
    package = Path(get_package_share_directory('coffee_robot_service'))
    settings = yaml.safe_load((package / 'config/service.yaml').read_text())

    def places():
        return [p for p in load_places() if p not in settings['not_for_delivery']]

    def drive(place):
        try:
            return driver.go(place)
        except RuntimeError as error:  # for example: no LiDAR data
            return str(error)

    def wait(seconds):
        """Wait, but keep handling ROS messages."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(driver, timeout_sec=0.1)

    database.parent.mkdir(parents=True, exist_ok=True)
    store = Store(database)
    worker = Worker(store, drive, settings, wait=wait)
    server = make_server(host, port, package / 'web', store, worker, places, settings['drinks'])
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'Order page:   http://localhost:{port}\n'
          f'Kitchen page: http://localhost:{port}/kitchen', flush=True)
    try:
        while not driver.client.wait_for_server(timeout_sec=5):
            worker.status = 'Waiting for navigation to start'
        worker.recover()
        while True:
            worker.step()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        if rclpy.ok():
            driver.cancel()


if __name__ == '__main__':
    main()
