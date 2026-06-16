#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <vector>
#include <string>
#include <map>
#include <cmath>

double deg2rad(double deg) {
    return deg * M_PI / 180.0;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("move_to_config", node_options);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner = std::thread([&executor]() { executor.spin(); });

    if (argc < 3) {
        RCLCPP_ERROR(node->get_logger(), "ZLE UZYCIE! Dostepne opcje:");
        RCLCPP_ERROR(node->get_logger(), "1. SRDF: ros2 run ur10e_ability_hand_description move_to_config <arm|hand> <nazwa_z_SRDF>");
        RCLCPP_ERROR(node->get_logger(), "2. STOPNIE: ros2 run ur10e_ability_hand_description move_to_config <arm|hand> <q1> <q2> <q3> <q4> <q5> <q6>");
        rclcpp::shutdown();
        spinner.join();
        return 1;
    }

    std::string part = argv[1];
    std::string group_name = "";

    if (part == "arm" || part == "ur10e") {
        group_name = "ur_manipulator";
    } else if (part == "hand") {
        group_name = "ability_hand";
    } else {
        RCLCPP_ERROR(node->get_logger(), "Nieznana czesc robota: %s. Wybierz 'arm' lub 'hand'.", part.c_str());
        rclcpp::shutdown();
        spinner.join();
        return 1;
    }

    using moveit::planning_interface::MoveGroupInterface;
    MoveGroupInterface move_group(node, group_name);
    move_group.setMaxVelocityScalingFactor(0.5);
    move_group.setMaxAccelerationScalingFactor(0.5);

    bool success = false;
    MoveGroupInterface::Plan plan;

    if (argc == 3) {
        std::string target_name = argv[2];
        RCLCPP_INFO(node->get_logger(), "Otrzymano cel SRDF dla '%s': %s", group_name.c_str(), target_name.c_str());
        
        move_group.setNamedTarget(target_name);
        success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    } 
    else if (argc == 8) {
        std::vector<double> target_joints;
        try {
            for (int i = 2; i <= 7; ++i) {
                double val_in_degrees = std::stod(argv[i]);
                target_joints.push_back(deg2rad(val_in_degrees));
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node->get_logger(), "Blad argumentow! Musza byc liczbami.");
            rclcpp::shutdown();
            spinner.join();
            return 1;
        }

        if (group_name == "ur_manipulator") {
            RCLCPP_INFO(node->get_logger(), "Reczny cel (radiany): [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]", 
                        target_joints[0], target_joints[1], target_joints[2], target_joints[3], target_joints[4], target_joints[5]);
            move_group.setJointValueTarget(target_joints);
        } else {
            RCLCPP_INFO(node->get_logger(), "Reczny cel (radiany): [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]", 
                        target_joints[0], target_joints[1], target_joints[2], target_joints[3], target_joints[4], target_joints[5]);
            std::map<std::string, double> hand_target = {
                {"index_q1", target_joints[0]},
                {"middle_q1", target_joints[1]},
                {"pinky_q1", target_joints[2]},
                {"ring_q1", target_joints[3]},
                {"thumb_q1", target_joints[4]},
                {"thumb_q2", target_joints[5]}
            };
            move_group.setJointValueTarget(hand_target);
        }
        
        success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    } 
    else {
        RCLCPP_ERROR(node->get_logger(), "Zla liczba argumentow! Potrzebujesz 1 nazwy albo 6 wartosci w stopniach.");
        rclcpp::shutdown();
        spinner.join();
        return 1;
    }

    if (success) {
        RCLCPP_INFO(node->get_logger(), "Planowanie udane! Wykonuje ruch...");
        move_group.execute(plan);
        RCLCPP_INFO(node->get_logger(), "Ruch zakonczony.");
    } else {
        RCLCPP_ERROR(node->get_logger(), "Blad planowania! Kolizja lub poza zasiegiem.");
    }

    rclcpp::shutdown();
    spinner.join();
    return 0;
}