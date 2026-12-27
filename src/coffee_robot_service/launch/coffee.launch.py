"""Everything: the office, navigation and the coffee service.

Order page: http://localhost:8080     Kitchen page: http://localhost:8080/kitchen
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='127.0.0.1',
                              description='0.0.0.0 lets phones on the same Wi-Fi open the page. '
                                          'There is no login, so use it only on a trusted network.'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('database', default_value='~/.ros/coffee_orders.db'),
        # The options of navigation.launch.py (headless, x, y, ...) work here too
        IncludeLaunchDescription(PathJoinSubstitution(
            [FindPackageShare('coffee_robot_navigation'), 'launch', 'navigation.launch.py'])),
        Node(package='coffee_robot_service', executable='coffee_service.py', output='screen',
             parameters=[{'host': LaunchConfiguration('host'),
                          'port': LaunchConfiguration('port'),
                          'database': LaunchConfiguration('database')}]),
    ])
