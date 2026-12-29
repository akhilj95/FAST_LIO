# FAST-LIO for the p-steer rig (Hesai QT128 + Xsens), replacing GLIM. ROS 2 port of
# launch/mapping_hesai_qt128.launch (ROS1 branch).
# Inputs:  /hesai/points, /imu/data, static TF base_link->imu (robot bringup).
# Outputs: TF map->odom (identity, no loop closure) ->base_link (gravity-aligned,
#          z-up), /lio_odom (odom frame), /lio_pose (PoseStamped, map frame), plus
#          FAST-LIO's own /Odometry, /path, /cloud_registered (camera_init frame).
# GLIM must NOT run at the same time (it also publishes odom->base_link).
# FAST-LIO tuning lives in config/hesai_qt128.yaml.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('fast_lio')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz2'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock (e.g. ros2 bag play --clock)'),
        Node(
            package='fast_lio', executable='fastlio_mapping', name='laser_mapping', output='screen',
            parameters=[os.path.join(share, 'config', 'hesai_qt128.yaml'),
                        {'use_sim_time': use_sim_time}]),
        # Hesai/IMU adapter in, gravity-aligned odom->base_link out
        Node(
            package='fast_lio', executable='hesai_qt128_bridge.py', name='hesai_qt128_bridge',
            output='screen',
            parameters=[{
                'map_frame': 'map',        # "" disables map->odom and /lio_pose
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'imu_frame': 'imu',
                # Crop FAST-LIO's input to a +/-30 m box, as hesai_qt128.yaml documents
                # (the bridge defaults to 60 m). On the airfield bags this drops only
                # ~1% of the points: most QT128 returns are within 30 m anyway.
                'crop_box': 30.0,
                'use_sim_time': use_sim_time,
            }]),
        Node(
            package='rviz2', executable='rviz2', name='rviz2', prefix='nice',
            arguments=['-d', os.path.join(share, 'rviz', 'fastlio.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
