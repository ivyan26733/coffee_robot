#!/usr/bin/env python3
"""Remove the gyro's constant error (its "bias").

Every gyro reports a little turning even when it is perfectly still. Left alone, the
robot slowly believes it is rotating. The trick: when the wheels are stopped, the true
turning speed is zero, so whatever the gyro reports must be the bias. We average it and
subtract it from every reading.

Reads  /imu/data_raw and /wheel/odom. Publishes the corrected /imu/data.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

WHEELS_STOPPED = 0.005  # below this speed (m/s or rad/s) the wheels count as stopped
MAX_BIAS = 0.02         # rad/s. Anything larger is real motion, e.g. someone moved the robot
SETTLE_TIME = 0.5       # seconds to wait after stopping, so vibration dies down
WINDOW = 500            # average over about 5 s of readings (100 per second)
MIN_SAMPLES = 100       # readings needed before we trust the average (about 1 s)
YAW_RATE_VARIANCE = 1.0e-5  # how noisy the gyro is; tells the EKF how far to trust it


class GyroCalibrator(Node):
    def __init__(self):
        super().__init__('gyro_calibrator')
        # Can be switched off to see how much the calibration helps
        self.enabled = self.declare_parameter('enabled', True).value
        self.bias = 0.0
        self.samples = 0
        self.stopped_since = None  # None means the wheels are moving
        self.pub = self.create_publisher(Imu, '/imu/data', 10)
        self.create_subscription(Odometry, '/wheel/odom', self.on_wheels, 10)
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, qos_profile_sensor_data)

    def on_wheels(self, msg):
        twist = msg.twist.twist
        moving = (abs(twist.linear.x) > WHEELS_STOPPED
                  or abs(twist.angular.z) > WHEELS_STOPPED)
        if moving:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = self.seconds(msg)

    def on_imu(self, msg):
        rate = msg.angular_velocity.z
        still = (self.stopped_since is not None
                 and self.seconds(msg) - self.stopped_since > SETTLE_TIME)
        if self.enabled and still and abs(rate) < MAX_BIAS:
            # Running average: each new reading nudges the estimate a little
            self.samples = min(self.samples + 1, WINDOW)
            self.bias += (rate - self.bias) / self.samples
            if self.samples == MIN_SAMPLES:
                self.get_logger().info(f'Gyro calibrated, bias {self.bias:+.4f} rad/s')

        # Until we have enough readings, pass the raw value through
        if self.samples >= MIN_SAMPLES:
            msg.angular_velocity.z = rate - self.bias
        msg.angular_velocity_covariance[8] = YAW_RATE_VARIANCE
        self.pub.publish(msg)

    @staticmethod
    def seconds(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


def main():
    rclpy.init()
    try:
        rclpy.spin(GyroCalibrator())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
