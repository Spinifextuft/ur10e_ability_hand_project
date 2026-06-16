import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("ur10e_ability_hand")
        .robot_description(file_path="config/ur10e_ability_hand.urdf.xacro")
        .robot_description_semantic(file_path="config/ur10e_ability_hand.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    moveit_control_node = Node(
        package="ur10e_ability_hand_description",
        executable="moveit_control_node",
        name="moveit_control_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True} 
        ],
    )

    return LaunchDescription([moveit_control_node])