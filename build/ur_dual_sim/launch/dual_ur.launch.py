# Copyright (c) 2021 PickNik, Inc.
# Modified for dual UR simulation by Grok 3 (xAI), 2025.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# ... (retaining the original license text) ...

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_arguments = []

    # General arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_description"), "urdf", "ur.urdf.xacro"]
            ),
            description="URDF/XACRO description file (absolute path) with the robot.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file_2",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_description"), "urdf", "ur2.urdf.xacro"]
            ),
            description="URDF/XACRO description file (absolute path) with the robot.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_description"), "rviz", "view_robot.rviz"]
            ),
            description="RViz config file (absolute path) to use when launching rviz.",
        )
    )

    # UR10e specific arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur10e_tf_prefix",
            default_value="ur10e_",
            description="TF prefix for UR10e joints.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur10e_safety_limits",
            default_value="true",
            description="Enables safety limits for UR10e if true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur10e_safety_pos_margin",
            default_value="0.15",
            description="Safety position margin for UR10e.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur10e_safety_k_position",
            default_value="20",
            description="Safety k-position factor for UR10e.",
        )
    )

    # UR3 specific arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur3_tf_prefix",
            default_value="ur3_",
            description="TF prefix for UR3 joints.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur3_safety_limits",
            default_value="true",
            description="Enables safety limits for UR3 if true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur3_safety_pos_margin",
            default_value="0.15",
            description="Safety position margin for UR3.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur3_safety_k_position",
            default_value="20",
            description="Safety k-position factor for UR3.",
        )
    )

    # Initialize Arguments
    description_file = LaunchConfiguration("description_file")
    description_file_2 = LaunchConfiguration("description_file_2")
    rviz_config_file = LaunchConfiguration("rviz_config_file")

    # UR10e arguments
    ur10e_tf_prefix = LaunchConfiguration("ur10e_tf_prefix")
    ur10e_safety_limits = LaunchConfiguration("ur10e_safety_limits")
    ur10e_safety_pos_margin = LaunchConfiguration("ur10e_safety_pos_margin")
    ur10e_safety_k_position = LaunchConfiguration("ur10e_safety_k_position")

    # UR3 arguments
    ur3_tf_prefix = LaunchConfiguration("ur3_tf_prefix")
    ur3_safety_limits = LaunchConfiguration("ur3_safety_limits")
    ur3_safety_pos_margin = LaunchConfiguration("ur3_safety_pos_margin")
    ur3_safety_k_position = LaunchConfiguration("ur3_safety_k_position")

    # UR10e robot description
    ur10e_robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file_2,
            " ",
            "safety_limits:=",
            ur10e_safety_limits,
            " ",
            "safety_pos_margin:=",
            ur10e_safety_pos_margin,
            " ",
            "safety_k_position:=",
            ur10e_safety_k_position,
            " ",
            "name:=",
            "ur10e",
            " ",
            "ur_type:=",
            "ur10e",
            " ",
            "tf_prefix:=",
            ur10e_tf_prefix,
             
        ]
    )
    ur10e_robot_description = {
        "robot_description": ParameterValue(value=ur10e_robot_description_content, value_type=str)
    }

    # UR3 robot description
    ur3_robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file,
            " ",
            "safety_limits:=",
            ur3_safety_limits,
            " ",
            "safety_pos_margin:=",
            ur3_safety_pos_margin,
            " ",
            "safety_k_position:=",
            ur3_safety_k_position,
            " ",
            "name:=",
            "ur3",
            " ",
            "ur_type:=",
            "ur3",
            " ",
            "tf_prefix:=",
            ur3_tf_prefix,
        ]
    )
    ur3_robot_description = {
        "robot_description": ParameterValue(value=ur3_robot_description_content, value_type=str)
    }

    # Nodes
    ur10e_robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="ur10e",
        name="robot_state_publisher",
        output="both",
        parameters=[ur10e_robot_description],
    )



    

    ur3_robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="ur3",
        name="robot_state_publisher",
        output="both",
        parameters=[ur3_robot_description],
    )



    

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    nodes_to_start = [
        ur10e_robot_state_publisher_node,
        
        ur3_robot_state_publisher_node,
     
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes_to_start)