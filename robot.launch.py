import os
from glob import glob

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def put(d, path, value):
    keys = path.split('/')
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = value


def make_slam_params():
    src = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async.yaml')
    with open(src) as f:
        cfg = yaml.safe_load(f)
    p = cfg['slam_toolbox']['ros__parameters']
    p.update({
        'use_sim_time': False,
        'odom_frame': 'odom',
        'map_frame': 'map',
        'base_frame': 'base_footprint',
        'scan_topic': '/scan',
        'mode': 'mapping',
        'resolution': 0.05,
        'max_laser_range': 12.0,
        'minimum_travel_distance': 0.2,
        'minimum_travel_heading': 0.2,
        'map_update_interval': 1.0,
        'transform_timeout': 1.0,
        'tf_buffer_duration': 30.0,
    })
    out = '/tmp/lidar_bot_slam.yaml'
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f)
    return out


def make_nav2_params():
    src = os.path.join(get_package_share_directory('nav2_bringup'), 'params', 'nav2_params.yaml')
    with open(src) as f:
        cfg = yaml.safe_load(f)

    for cm in ('local_costmap', 'global_costmap'):
        base = f'{cm}/{cm}/ros__parameters'
        put(cfg, base + '/use_sim_time', False)
        put(cfg, base + '/robot_radius', 0.11)
        put(cfg, base + '/transform_tolerance', 0.5)
        put(cfg, base + '/inflation_layer/inflation_radius', 0.25)
        put(cfg, base + '/inflation_layer/cost_scaling_factor', 5.0)

    cs = cfg['controller_server']['ros__parameters']
    cs['controller_frequency'] = 20.0
    cs['failure_tolerance'] = 1.0
    cs['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 0.18,
        'lookahead_dist': 0.4,
        'min_lookahead_dist': 0.25,
        'max_lookahead_dist': 0.7,
        'lookahead_time': 1.5,
        'rotate_to_heading_angular_vel': 0.8,
        'transform_tolerance': 0.5,
        'use_velocity_scaled_lookahead_dist': False,
        'min_approach_linear_velocity': 0.05,
        'approach_velocity_scaling_dist': 0.4,
        'use_collision_detection': True,
        'max_allowed_time_to_collision_up_to_carrot': 1.0,
        'use_regulated_linear_velocity_scaling': True,
        'use_cost_regulated_linear_velocity_scaling': False,
        'regulated_linear_scaling_min_radius': 0.6,
        'regulated_linear_scaling_min_speed': 0.08,
        'use_rotate_to_heading': True,
        'rotate_to_heading_min_angle': 0.6,
        'max_angular_accel': 2.0,
        'allow_reversing': False,
        'max_robot_pose_search_dist': 10.0,
    }
    if 'general_goal_checker' in cs:
        cs['general_goal_checker']['xy_goal_tolerance'] = 0.12
        cs['general_goal_checker']['yaw_goal_tolerance'] = 0.3

    put(cfg, 'behavior_server/ros__parameters/transform_tolerance', 0.5)
    put(cfg, 'bt_navigator/ros__parameters/transform_tolerance', 0.5)

    vs = cfg['velocity_smoother']['ros__parameters']
    vs['max_velocity'] = [0.22, 0.0, 1.0]
    vs['min_velocity'] = [-0.15, 0.0, -1.0]
    vs['max_accel'] = [0.6, 0.0, 2.0]
    vs['max_decel'] = [-0.8, 0.0, -2.5]

    out = '/tmp/lidar_bot_nav2.yaml'
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f)
    return out


def generate_launch_description():
    desc_share = get_package_share_directory('lidar_bot_description')
    xacro_file = sorted(glob(os.path.join(desc_share, '**', '*.xacro'), recursive=True))[0]
    rviz_file = os.path.join(get_package_share_directory('lidar_bot_bringup'), 'rviz', 'robot.rviz')

    esp_ip = LaunchConfiguration('esp_ip')
    slam = LaunchConfiguration('slam')
    nav = LaunchConfiguration('nav')
    teleop = LaunchConfiguration('teleop')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    agent = ExecuteProcess(
        cmd=['bash', '-c',
             'source ~/microros_ws/install/local_setup.bash && '
             'exec ~/microros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent udp4 --port 8888'],
        output='screen',
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    odom = Node(
        package='lidar_bot_bringup',
        executable='odom_node',
        parameters=[{'wheel_radius': 0.0325, 'wheel_separation': 0.1613}],
        output='screen',
    )

    lidar_reset = Node(
        package='lidar_bot_bringup',
        executable='lidar_reset',
        arguments=[esp_ip],
        output='screen',
    )

    lidar = TimerAction(
        period=6.0,
        actions=[Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            output='screen',
            parameters=[{
                'channel_type': 'tcp',
                'tcp_ip': esp_ip,
                'tcp_port': 20108,
                'frame_id': 'lidar_link',
                'scan_mode': 'Standard',
                'angle_compensate': True,
            }],
        )],
    )

    slam_launch = TimerAction(
        period=9.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': make_slam_params(),
            }.items(),
            condition=IfCondition(slam),
        )],
    )

    nav_launch = TimerAction(
        period=13.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': make_nav2_params(),
                'autostart': 'true',
                'use_composition': 'False',
            }.items(),
            condition=IfCondition(nav),
        )],
    )

    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        prefix='xterm -geometry 72x22 -fa Monospace -fs 11 -T Teleop -e',
        parameters=[{'speed': 0.15, 'turn': 0.5}],
        condition=IfCondition(teleop),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument('esp_ip', default_value='10.1.1.130'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true'),
        agent,
        rsp,
        odom,
        lidar_reset,
        lidar,
        slam_launch,
        nav_launch,
        teleop_node,
        rviz,
    ])
