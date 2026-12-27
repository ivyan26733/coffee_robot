#!/usr/bin/env python3
"""Pretends that the room is dark, and makes the infrared picture (simulation only).

Gazebo has no infrared camera. A real depth camera has its own small infrared lamp, invisible
to us. So its picture is grey, does not need room light, and gets darker further away. We
calculate such a picture from the normal one. The real robot does not need this program.
"""
import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraLight(Node):
    def __init__(self):
        super().__init__('camera_light')
        self.light = self.declare_parameter('room_light', 1.0).value  # 1 = day, 0 = night
        self.noise = np.random.default_rng(1)
        self.colour = self.create_publisher(Image, 'people_camera/image', 5)
        self.infrared = self.create_publisher(Image, 'people_camera/infrared', 5)
        both = [message_filters.Subscriber(self, Image, f'people_camera/{name}',
                                           qos_profile=5)
                for name in ('lit_image', 'depth')]
        self.together = message_filters.TimeSynchronizer(both, 5)
        self.together.registerCallback(self.on_pictures)

    def on_pictures(self, picture, depth):
        lit = np.frombuffer(picture.data, np.uint8).reshape(picture.height, picture.width, 3)
        metres = np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.width)

        # Infrared: full brightness up to 2 m, then the light gets weaker with distance squared
        lamp = np.minimum(1, (2 / np.maximum(metres, 0.1)) ** 2)
        grey = lit.mean(axis=2) * lamp + self.noise.normal(0, 3, metres.shape)
        self.infrared.publish(Image(
            header=picture.header, height=picture.height, width=picture.width,
            encoding='mono8', step=picture.width,
            data=np.clip(grey, 0, 255).astype(np.uint8).tobytes()))

        if self.light < 1:
            dim = lit * self.light + self.noise.normal(0, 3, lit.shape)
            picture.data = np.clip(dim, 0, 255).astype(np.uint8).tobytes()
        self.colour.publish(picture)


def main():
    rclpy.init()
    try:
        rclpy.spin(CameraLight())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
