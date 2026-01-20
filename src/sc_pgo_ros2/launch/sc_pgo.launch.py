#!/usr/bin/env python3

# ============================================
# Integrated Launch: FAST-LIO + SC-PGO for Mid-360
# ============================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    # ========================================
    # Package directories
    # ========================================
    sc_pgo_dir = get_package_share_directory('sc_pgo_ros2')
    
    # Try to find FAST-LIO package
    try:
        fast_lio_dir = get_package_share_directory('fast_lio')
        fast_lio_available = True
    except Exception:
        fast_lio_dir = ''
        fast_lio_available = False
        print("WARNING: fast_lio package not found!")

    # ========================================
    # Launch arguments
    # ========================================
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz'
    )

    declare_launch_fast_lio = DeclareLaunchArgument(
        'launch_fast_lio',
        default_value='true',
        description='Launch FAST-LIO node'
    )

    # ========================================
    # Configuration files
    # ========================================
    sc_pgo_config = os.path.join(sc_pgo_dir, 'config', 'params_mid360.yaml')
    rviz_config = os.path.join(sc_pgo_dir, 'rviz', 'sc_pgo.rviz')

    # ========================================
    # Nodes
    # ========================================
    
    # SC-PGO Node (with delay to let FAST-LIO start first)
    sc_pgo_node = TimerAction(
        period=2.0,  # Wait 2 seconds for FAST-LIO to start
        actions=[
            Node(
                package='sc_pgo_ros2',
                executable='laser_pgo_node',
                name='laser_pgo_node',
                output='screen',
                parameters=[
                    sc_pgo_config,
                    {'use_sim_time': LaunchConfiguration('use_sim_time')}
                ],
                remappings=[
                    # Remap to FAST-LIO output topics
                    ('/cloud_registered_body', '/cloud_registered_body'),
                    ('/Odometry', '/Odometry'),
                ]
            )
        ]
    )

    # RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    # ========================================
    # Build Launch Description
    # ========================================
    ld = LaunchDescription()

    # Arguments
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_rviz)
    ld.add_action(declare_launch_fast_lio)

    # Nodes
    ld.add_action(sc_pgo_node)
    ld.add_action(rviz_node)

    return ld