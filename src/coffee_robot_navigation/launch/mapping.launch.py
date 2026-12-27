"""Make a map: start the office simulation, SLAM Toolbox and RViz.

Drive the robot around, then save the map (see README.md).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare('coffee_robot_navigation')
    sim = FindPackageShare('coffee_robot_sim')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('mapping_rviz', default_value='true'),

        # 1. The robot in the virtual office. Its own RViz is off; we open a map view below.
        IncludeLaunchDescription(
            PathJoinSubstitution([sim, 'launch', 'sim.launch.py']),
            launch_arguments={'world': 'office', 'rviz': 'false',
                              'headless': LaunchConfiguration('headless')}.items()),

        # 2. The map maker
        LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                      name='slam_toolbox', namespace='', autostart=True, output='screen',
                      parameters=[PathJoinSubstitution([here, 'config', 'slam.yaml']),
                                  {'use_sim_time': True}]),

        # 3. RViz, looking down on the map
        Node(package='rviz2', executable='rviz2', name='rviz_map',
             arguments=['-d', PathJoinSubstitution([here, 'rviz', 'mapping.rviz'])],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('mapping_rviz'))),
    ])
