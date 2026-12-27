"""Drive by itself: the office simulation, the saved map, Nav2 and RViz.

Then send it somewhere: ros2 run coffee_robot_navigation go_to.py conference_room
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare('coffee_robot_navigation')
    settings = PathJoinSubstitution([here, 'config', 'nav2.yaml'])
    sim_time = {'use_sim_time': True}

    def map_file(ending):
        return {'yaml_filename': PathJoinSubstitution(
            [here, 'maps', [LaunchConfiguration('map'), ending, '.yaml']])}

    # Must be the printed size, otherwise every distance to a marker is wrong
    config = Path(get_package_share_directory('coffee_robot_navigation')) / 'config'
    marker_size = yaml.safe_load((config / 'markers.yaml').read_text())['size']

    parts = []

    def part(package, plugin, name, extra=None, rename=()):
        """Add one Nav2 program to the list."""
        parts.append(ComposableNode(
            package=package, plugin=plugin, name=name, remappings=list(rename),
            parameters=[settings, sim_time] + ([extra] if extra else [])))

    # The map, its three extra layers, and finding our position on it
    part('nav2_map_server', 'nav2_map_server::MapServer', 'map_server', map_file(''))
    for layer in ('glass', 'private', 'speed'):
        part('nav2_map_server', 'nav2_map_server::MapServer', f'{layer}_mask_server',
             map_file(f'_{layer}'))
        part('nav2_map_server', 'nav2_map_server::CostmapFilterInfoServer',
             f'{layer}_info_server')
    part('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl')

    # Driving. Speed commands pass through a chain before they reach the wheels:
    # controller -> cmd_vel_nav -> smoother -> cmd_vel_smoothed -> collision monitor -> cmd_vel
    part('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server',
         rename=[('cmd_vel', 'cmd_vel_nav')])
    part('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server')
    part('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server',
         rename=[('cmd_vel', 'cmd_vel_nav')])
    part('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
         'velocity_smoother', rename=[('cmd_vel', 'cmd_vel_nav')])
    part('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
         'collision_monitor')
    part('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator',
         {'default_nav_to_pose_bt_xml': PathJoinSubstitution(
             [here, 'behavior_trees', 'drive_to_place.xml'])})

    # Nav2 programs start idle. The manager switches them on in this order, and stops the
    # robot if one of them crashes.
    names = ['map_server', 'glass_mask_server', 'glass_info_server', 'private_mask_server',
             'private_info_server', 'speed_mask_server', 'speed_info_server', 'amcl',
             'controller_server', 'planner_server', 'behavior_server', 'velocity_smoother',
             'collision_monitor', 'bt_navigator']
    part('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
         'lifecycle_manager', {'autostart': True, 'node_names': names, 'bond_timeout': 20.0})

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('navigation_rviz', default_value='true'),
        # Where the robot really stands when it is switched on. It is not told: it has to find
        # out. Example: x:=10.5 y:=4 direction:=90 puts it inside cabin A.
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='1.0'),
        DeclareLaunchArgument('direction', default_value='0'),
        DeclareLaunchArgument('memory_file', default_value='~/.ros/coffee_robot_position.yaml',
                              description='Where the robot remembers its last position'),
        DeclareLaunchArgument('room_light', default_value='1.0',
                              description='1 = daylight, 0.02 = night (people camera only)'),
        DeclareLaunchArgument('map', default_value='office',
                              description='Name of a map in the maps folder'),

        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('coffee_robot_sim'), 'launch',
                                  'sim.launch.py']),
            launch_arguments={'world': 'office', 'rviz': 'false',
                              'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
                              'direction': LaunchConfiguration('direction'),
                              'headless': LaunchConfiguration('headless')}.items()),

        # All Nav2 parts share one process (a "container"), which saves a lot of work for
        # the computer compared with a dozen separate programs.
        ComposableNodeContainer(
            name='nav2_container', namespace='', package='rclcpp_components',
            executable='component_container',
            arguments=['--isolated', '--executor-type', 'single-threaded'],
            parameters=[settings, sim_time], composable_node_descriptions=parts,
            output='screen'),

        # Reads the markers on the walls. It publishes where each one is, seen from the camera.
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag',
             remappings=[('image_rect', '/colour/image'),
                         ('camera_info', '/colour/camera_info')],
             parameters=[sim_time, {'family': '36h11', 'size': marker_size,
                                    'pose_estimation_method': 'pnp',
                                    'detector.decimate': 1.0, 'max_hamming': 0}]),

        # Notices people and slows down near them. It also passes on the slow zones' limits, so
        # it is started again if it ever crashes.
        Node(package='coffee_robot_people', executable='people_watcher.py',
             parameters=[sim_time], respawn=True, output='screen'),
        # Simulation only: makes the infrared picture, and darkness if we ask for it
        Node(package='coffee_robot_sim', executable='camera_light.py',
             parameters=[sim_time, {'room_light': ParameterValue(
                 LaunchConfiguration('room_light'), value_type=float)}]),

        # After switching on: am I at the dock, or where I was switched off?
        Node(package='coffee_robot_navigation', executable='position_memory.py',
             parameters=[sim_time, {'file': LaunchConfiguration('memory_file')}],
             output='screen'),

        Node(package='rviz2', executable='rviz2', name='rviz_navigation',
             arguments=['-d', PathJoinSubstitution([here, 'rviz', 'navigation.rviz'])],
             parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('navigation_rviz'))),
    ])
