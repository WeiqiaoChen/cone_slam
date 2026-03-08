from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    pkg_share = FindPackageShare('cone_slam')

    config_file = PathJoinSubstitution([pkg_share, 'config', 'cone_slam_params.yaml'])

    return LaunchDescription([
        # ── Launch arguments ──────────────────────────────
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/Odometry',
            description='FAST-LIO2 odometry topic'
        ),
        DeclareLaunchArgument(
            'cone_topic',
            default_value='/cone_detections',
            description='Camera cone detection topic'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),

        # ── Cone SLAM node ────────────────────────────────
        Node(
            package='cone_slam',
            executable='cone_slam_node',
            name='cone_slam_node',
            output='screen',
            parameters=[
                config_file,
                {'use_sim_time': LaunchConfiguration('use_sim_time')}
            ],
            remappings=[
                ('/Odometry',        LaunchConfiguration('odom_topic')),
                ('/cone_detections', LaunchConfiguration('cone_topic')),
            ],
        ),

        # ── RViz2 visualization ───────────────────────────
        # Uncomment to launch RViz automatically:
        # Node(
        #     package='rviz2',
        #     executable='rviz2',
        #     name='rviz2',
        #     arguments=['-d', PathJoinSubstitution([pkg_share, 'config', 'cone_slam.rviz'])],
        # ),
    ])
