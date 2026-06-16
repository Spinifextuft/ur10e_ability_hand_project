from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from moveit_configs_utils import MoveItConfigsBuilder
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    moveit_pkg = get_package_share_directory("ur10e_ability_hand_moveit_config")
    
    moveit_config = (
        MoveItConfigsBuilder("ur10e_ability_hand", package_name="ur10e_ability_hand_moveit_config")
        .robot_description(file_path="config/ur10e_ability_hand.urdf.xacro")
        .robot_description_semantic(file_path="config/ur10e_ability_hand.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


    ros2_controllers_path = os.path.join(moveit_pkg, "config", "ros2_controllers.yaml")

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(), 
            {"use_sim_time": True},   
            {"publish_robot_description": True},
        ],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
    )

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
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

    def spawn_controller(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
        )

    return LaunchDescription([
        static_tf,
        robot_state_publisher,
        move_group_node,
        ros2_control_node,
        spawn_controller("joint_state_broadcaster"),
        spawn_controller("ur_manipulator_controller"),
        spawn_controller("ability_hand_controller"),
    ])