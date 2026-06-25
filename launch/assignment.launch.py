#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # --- Package directories ---
    ir_launch_share = get_package_share_directory('ir_launch')
    my_pkg_share    = get_package_share_directory('group11_assignment_2')

    # --- MoveIt configuration ---
    moveit_config = MoveItConfigsBuilder(
        "ir_gripper",
        package_name="ir_movit_config"
    ).to_moveit_configs()

    # --- 1. Simulazione del professore (Gazebo + MoveIt + RViz) ---
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ir_launch_share, 'launch', 'assignment_2.launch.py')
        )
    )

    # --- 2. Camera AprilTag ---
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_pkg_share, 'launch', 'camera.launch.py')
        )
    )

    # --- 3. Vision Node ---
    vision_node = Node(
        package='group11_assignment_2',
        executable='visionNode.py',
        name='vision_node',
        output='screen',
        parameters=[{'use_sim_time': True,
                    'tag_size': 0.065,
                    'cube_height': 0.1,}]
    )

    # --- 4. Manipulator Node ---
    manipulator_node = Node(
    package='group11_assignment_2',
    executable='manipulator_node',
    name='manipulator_node',
    output='screen',
    parameters=[{'use_sim_time': True}]
    )

    # --- 5. Brain Node (commentato finche' manipulator non funziona) ---
    brain_node = Node(
        package='group11_assignment_2',
        executable='brainNode.py',
        name='brain_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # Il manipulator parte con un delay di 10 secondi per dare tempo
    # a Gazebo e MoveIt di inizializzarsi completamente
    brain_node_delayed = TimerAction(
        period=25.0,
        actions=[brain_node]
    )
    manipulator_node_delayed = TimerAction(
        period=20.0,
        actions=[manipulator_node]
    )
    vision_node_delayed = TimerAction(
        period=15.0,
        actions=[vision_node]
    )

    return LaunchDescription([
        simulation_launch,
        camera_launch,
        vision_node_delayed,
        manipulator_node_delayed,
        brain_node_delayed,
    ])
