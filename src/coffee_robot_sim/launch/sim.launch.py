"""Start Gazebo, spawn the robot and start its controllers."""
import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def check_packages():
    """Stop before starting anything if this terminal does not know all our packages."""
    for name in ('coffee_robot_description', 'coffee_robot_control',
                 'coffee_robot_localization'):
        try:
            get_package_share_directory(name)
        except PackageNotFoundError:
            raise RuntimeError(
                f'Package {name} not found. Run this first, then launch again: '
                'source ~/Desktop/coffee_robot/install/setup.bash') from None


def check_not_already_running():
    """Two robot simulations at once would fight over the same topics, so allow only one.

    Linux lists every running program under /proc. We look there for any Gazebo that runs
    our world or has loaded wheel controllers, even one started from another project.
    ROS_DOMAIN_ID keeps ROS programs apart on purpose (used in tests).
    """
    running = []
    for process in Path('/proc').glob('[0-9]*'):
        try:
            command = (process / 'cmdline').read_bytes().decode(errors='ignore')
            if 'gz-sim-main' not in command:
                continue
            libraries = (process / 'maps').read_text(errors='ignore')
            environment = (process / 'environ').read_bytes().decode(errors='ignore')
        except OSError:
            continue  # it just ended, or belongs to another user
        settings = dict(item.split('=', 1) for item in environment.split('\0')
                        if '=' in item)
        same_domain = (settings.get('ROS_DOMAIN_ID', '0')
                       == os.environ.get('ROS_DOMAIN_ID', '0'))
        has_robot = ('coffee_robot_sim/worlds' in command or 'gz_ros2_control' in libraries)
        if same_domain and has_robot:
            running.append(process.name)
    if running:
        raise RuntimeError(
            'Another robot simulation is already running. Press Ctrl+C in its terminal. '
            f'If it has no terminal, stop it with: kill {" ".join(sorted(running, key=int))}')


def generate_launch_description():
    check_packages()
    check_not_already_running()

    # Find our packages, wherever they are installed
    description = FindPackageShare('coffee_robot_description')
    control = FindPackageShare('coffee_robot_control')
    sim = FindPackageShare('coffee_robot_sim')
    localization = FindPackageShare('coffee_robot_localization')

    controllers = PathJoinSubstitution([control, 'config', 'controllers.yaml'])
    world = PathJoinSubstitution([sim, 'worlds', [LaunchConfiguration('world'), '.sdf']])

    # Where the robot starts, depending on the world
    def start(test_room, office):
        return PythonExpression(
            ["'", office, "' if '", LaunchConfiguration('world'), "' == 'office' else '",
             test_room, "'"])
    # xacro turns our robot file (with variables and maths) into plain URDF text.
    # Every program that needs to know the robot's shape uses this text.
    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution([description, 'urdf', 'coffee_robot.urdf.xacro']),
            ' controllers_file:=', controllers]),
        value_type=str)

    # Extra Gazebo options when running without a window (useful for tests)
    server_flags = PythonExpression([
        "'-s --headless-rendering ' if '", LaunchConfiguration('headless'),
        "'.lower() == 'true' else ''"])

    return LaunchDescription([
        # Give our Gazebo a private channel, so no other open Gazebo can take our world
        # or robot. To use "gz" commands yourself: export GZ_PARTITION=coffee_robot
        SetEnvironmentVariable('GZ_PARTITION',
                               os.environ.get('GZ_PARTITION', 'coffee_robot')),

        # Options you can set on the command line, e.g. rviz:=false
        DeclareLaunchArgument('world', default_value='test_room',
                              choices=['test_room', 'office']),
        # Where to put the robot: metres, and degrees (0 = facing right, 90 = facing up)
        DeclareLaunchArgument('x', default_value=start('-3.0', '1.0')),
        DeclareLaunchArgument('y', default_value=start('-2.0', '1.0')),
        DeclareLaunchArgument('direction', default_value='0'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'left_wheel_scale', default_value='1.0',
            description='Left wheel radius assumed by odometry, relative to the true '
                        'radius. 1.01 imitates a 1% calibration error.'),
        DeclareLaunchArgument('gyro_calibration', default_value='true',
                              description='false shows what an uncorrected gyro does'),

        # 1. Start Gazebo with our room. "-r" means start running, not paused.
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
            launch_arguments={
                'gz_args': ['-r ', server_flags, world],
                'on_exit_shutdown': 'true'}.items()),

        # 2. Share the robot model and where each part is relative to the others
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        # 3. Place the robot in the world (in the office, at its dock)
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'coffee_robot',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-Y', PythonExpression(
                            [LaunchConfiguration('direction'), ' * 3.14159265 / 180']),
                        '-z', '0.01']),
        # 4. Copy sensor data from Gazebo to ROS 2 (see config/bridge.yaml)
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{
                 'config_file': PathJoinSubstitution([sim, 'config', 'bridge.yaml']),
                 'use_sim_time': True}]),

        # 5. Switch on the wheel controllers.
        # "-r a:=b" renames a topic, so commands arrive on the usual name /cmd_vel.
        # Controllers can only activate once simulated time is running. Gazebo can sit
        # paused or stalled at startup, so wait up to 10 minutes instead of the default 5 s.
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'diff_drive_controller',
                        '--param-file', controllers,
                        '--controller-manager-timeout', '600',
                        '--switch-timeout', '600',
                        '--service-call-timeout', '600',
                        '--controller-ros-args',
                        ['-r /diff_drive_controller/cmd_vel:=/cmd_vel '
                         '-r /diff_drive_controller/odom:=/wheel/odom '
                         '-p left_wheel_radius_multiplier:=',
                         LaunchConfiguration('left_wheel_scale')]]),

        # 6. Combine wheels and gyro into one position estimate, published on /odom
        IncludeLaunchDescription(
            PathJoinSubstitution([localization, 'launch', 'localization.launch.py']),
            launch_arguments={
                'use_sim_time': 'true',
                'gyro_calibration': LaunchConfiguration('gyro_calibration')}.items()),

        # 7. Open RViz to see what the robot senses
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([description, 'rviz', 'robot.rviz'])],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
