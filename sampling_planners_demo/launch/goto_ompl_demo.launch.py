"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Purpose: Launches all of the needed nodes to make the robot navigate using
planners implemented in OMPL
"""

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def generate_launch_description():
    """Contains all of the parameters and nodes to be launched"""

    # ===========================================
    # ! PACKAGES DIRECTORIES
    # ===========================================
    sampling_planners_demo_dir = FindPackageShare(
        package="sampling_planners_demo"
    ).find("sampling_planners_demo")

    # ===========================================
    # ! ARGUMENTS
    # ===========================================
    declare_online = DeclareLaunchArgument(
        "online",
        default_value="false",
        description="Makes the planner work in an online manner by replanning.",
    )

    # ===========================================
    # ! NODES
    # ===========================================
    navigator_node = Node(
        package="sampling_planners_demo",
        executable="ompl_planning_demo",
        name="ompl_planning_demo_node",
        output="screen",
        parameters=[
            sampling_planners_demo_dir + "/config/ompl_params.yaml",
            {
                "online": LaunchConfiguration("online"),
            },
        ],
        emulate_tty=True,
    )

    path_follower_node = Node(
        package="path_follower",
        executable="path_follower",
        name="path_follower_node",
        output="screen",
        parameters=[{"linear_velocity": 0.1, "angular_velocity": 0.6}],
        condition=IfCondition(LaunchConfiguration("enable_move", default=True)),
    )

    # ===========================================
    # ! LAUNCH DESCRIPTION DECLARATION
    # ===========================================
    ld = LaunchDescription()

    # ===========================================
    # ! ADDING ARGUMENTS
    # ===========================================
    ld.add_action(declare_online)

    # ===========================================
    # ! ADDING NODES
    # ===========================================
    ld.add_action(navigator_node)
    ld.add_action(path_follower_node)

    return ld
