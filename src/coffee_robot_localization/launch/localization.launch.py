"""Start position estimation: gyro calibration, then the EKF.

The real robot will use this same file with use_sim_time:=false.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    calibrate = ParameterValue(LaunchConfiguration('gyro_calibration'), value_type=bool)
    ekf_config = PathJoinSubstitution(
        [FindPackageShare('coffee_robot_localization'), 'config', 'ekf.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('gyro_calibration', default_value='true'),
        Node(package='coffee_robot_localization', executable='gyro_calibrator.py',
             parameters=[{'use_sim_time': sim_time, 'enabled': calibrate}]),
        # The EKF calls its output /odometry/filtered. We rename it to /odom, the name
        # other tools such as Nav2 expect.
        # A "lifecycle" node starts idle and must be activated; autostart does that for us.
        LifecycleNode(package='robot_localization', executable='ekf_node',
                      name='ekf_filter_node', namespace='', autostart=True,
                      parameters=[ekf_config, {'use_sim_time': sim_time}],
                      remappings=[('odometry/filtered', '/odom')]),
    ])
