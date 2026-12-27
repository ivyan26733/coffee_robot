"""Drives the robot to named places. Used by go_to.py and by the coffee service."""
import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from .rescue import Rescue


def load_places():
    """Return {name: [x, y, direction in degrees]} from places.yaml."""
    config = Path(get_package_share_directory('coffee_robot_navigation')) / 'config'
    return yaml.safe_load((config / 'places.yaml').read_text())['places']


class Driver(Node):
    def __init__(self, name='go_to'):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        # An "action" is a request for a long job: it gives progress updates and a result
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.rescue = Rescue(self)   # finds our position and leaves tight corners
        self.goal_handle = None
        self.last_report = 0.0
        self.metres_left = None

    def say(self, text):
        print(text, flush=True)

    def on_progress(self, msg):
        here = msg.feedback.current_pose.pose.position
        self.rescue.back_to_normal(here.x, here.y)
        self.metres_left = msg.feedback.distance_remaining
        if time.monotonic() - self.last_report > 3:
            self.last_report = time.monotonic()
            self.say(f'   {self.metres_left:.1f} m to go')

    def go(self, name):
        """Drive to a place. Returns None on arrival, or the problem as text."""
        problem = self.rescue.prepare()
        if problem:
            self.say(problem)
            return problem
        x, y, degrees = load_places()[name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        # ROS wants rotation as a quaternion; for turning on a flat floor only z and w matter
        goal.pose.pose.orientation.z = math.sin(math.radians(degrees) / 2)
        goal.pose.pose.orientation.w = math.cos(math.radians(degrees) / 2)

        self.say(f'GOING to {name}')
        self.last_report = time.monotonic()
        # Just after starting, navigation refuses goals until all its parts are ready
        end = time.monotonic() + 60
        while True:
            request = self.client.send_goal_async(goal, feedback_callback=self.on_progress)
            rclpy.spin_until_future_complete(self, request)
            if request.result().accepted:
                break
            if time.monotonic() > end:
                problem = 'REFUSED: navigation is not ready.'
                self.say(problem)
                return problem
            time.sleep(1)
        self.goal_handle = request.result()
        result = self.goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        self.goal_handle = self.metres_left = None
        if result.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.say(f'ARRIVED at {name}')
            return None
        # The technical reason is for us; people get a short sentence
        self.say(f'BLOCKED on the way to {name}: '
                 f'{result.result().result.error_msg or "no way through"}')
        return 'Something is blocking my way.'

    def cancel(self):
        """Stop the robot during a trip."""
        if self.goal_handle:
            self.say('\nCancelling, the robot will stop')
            rclpy.spin_until_future_complete(
                self, self.goal_handle.cancel_goal_async(), timeout_sec=3)
