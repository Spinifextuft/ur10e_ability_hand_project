import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_pkg = get_package_share_directory("ur10e_ability_hand_moveit_config")
    ros2_controllers_path = os.path.join(moveit_pkg, "config", "ros2_controllers.yaml")

    moveit_config = (
        MoveItConfigsBuilder("ur10e_ability_hand")
        .robot_description(file_path="config/ur10e_ability_hand.urdf.xacro")
        .robot_description_semantic(file_path="config/ur10e_ability_hand.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_config.robot_description,
            ros2_controllers_path,
            {"use_sim_time": True},
        ],
        output="screen",
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
            {"publish_robot_description": True},
            {"publish_robot_description_semantic": True},
            {"publish_robot_description_kinematics": True},
        ],
    )

    def spawn_controller(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
        )

    return LaunchDescription([
        rsp_node,
        ros2_control_node, 
        move_group_node,
        spawn_controller("joint_state_broadcaster"),
        spawn_controller("ur_manipulator_controller"),
        spawn_controller("ability_hand_controller"),
    ])