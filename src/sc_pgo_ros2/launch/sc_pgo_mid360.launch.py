#!/usr/bin/env python3

# ============================================
# SC-PGO ROS2 Launch File for Mid-360
# Complete system: FAST-LIO + SC-PGO
# ============================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    # ========================================
    # Get package directories
    # ========================================
    sc_pgo_dir = get_package_share_directory('sc_pgo_ros2')
    
    # Try to get FAST-LIO directory (may not be installed)
    try:
        fast_lio_dir = get_package_share_directory('fast_lio')
        fast_lio_available = True
    except Exception:
        fast_lio_dir = ''
        fast_lio_available = False

    # Try to get Livox driver directory
    try:
        livox_dir = get_package_share_directory('livox_ros_driver2')
        livox_available = True
    except Exception:
        livox_dir = ''
        livox_available = False

    # ========================================
    # Declare launch arguments
    # ========================================
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )

    declare_launch_fast_lio = DeclareLaunchArgument(
        'launch_fast_lio',
        default_value='false',
        description='Launch FAST-LIO node'
    )

    declare_launch_livox_driver = DeclareLaunchArgument(
        'launch_livox_driver',
        default_value='false',
        description='Launch Livox driver'
    )

    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz'
    )

    # ========================================
    # Get configurations
    # ========================================
    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_fast_lio = LaunchConfiguration('launch_fast_lio')
    launch_livox_driver = LaunchConfiguration('launch_livox_driver')
    rviz_enabled = LaunchConfiguration('rviz')

    # ========================================
    # Config files
    # ========================================
    sc_pgo_config = os.path.join(sc_pgo_dir, 'config', 'params_mid360.yaml')
    rviz_config = os.path.join(sc_pgo_dir, 'rviz', 'sc_pgo.rviz')

    # ========================================
    # Nodes
    # ========================================
    
    # SC-PGO Node
    laser_pgo_node = Node(
        package='sc_pgo_ros2',
        executable='laser_pgo_node',
        name='laser_pgo_node',
        output='screen',
        parameters=[
            sc_pgo_config,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            # FAST-LIO output topics
            ('/cloud_registered_body', '/cloud_registered_body'),
            ('/Odometry', '/Odometry'),
        ]
    )

    # RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_enabled)
    )

    # ========================================
    # Build launch description
    # ========================================
    ld = LaunchDescription()

    # Arguments
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_launch_fast_lio)
    ld.add_action(declare_launch_livox_driver)
    ld.add_action(declare_rviz)

    # Log info
    ld.add_action(LogInfo(msg='Starting SC-PGO ROS2 for Mid-360...'))

    # Nodes
    ld.add_action(laser_pgo_node)
    ld.add_action(rviz_node)

    return ld