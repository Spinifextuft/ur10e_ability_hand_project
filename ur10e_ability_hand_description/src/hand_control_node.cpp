#include <memory>
#include <thread>
#include <vector>
#include <map>
#include <string>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

double deg2rad(double deg) {
    return deg * M_PI / 180.0;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto move_group_node = rclcpp::Node::make_shared("hand_control_node", node_options);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(move_group_node);
    std::thread spinner = std::thread([&executor]() { executor.spin(); });

    using moveit::planning_interface::MoveGroupInterface;
    MoveGroupInterface hand_group(move_group_node, "ability_hand");

    hand_group.setMaxVelocityScalingFactor(0.5);
    hand_group.setMaxAccelerationScalingFactor(0.5);

    std::vector<std::map<std::string, double>> hand_trajectory = {
        {
            {"index_q1", deg2rad(0.0)}, {"middle_q1", deg2rad(0.0)}, 
            {"pinky_q1", deg2rad(0.0)}, {"ring_q1", deg2rad(0.0)}, 
            {"thumb_q1", deg2rad(0.0)}, {"thumb_q2", deg2rad(0.0)}
        },
        {
            {"index_q1", deg2rad(60.0)}, {"middle_q1", deg2rad(60.0)}, 
            {"pinky_q1", deg2rad(60.0)}, {"ring_q1", deg2rad(60.0)}, 
            {"thumb_q1", deg2rad(45.0)}, {"thumb_q2", deg2rad(45.0)}
        },
        {
            {"index_q1", deg2rad(0.0)}, {"middle_q1", deg2rad(0.0)}, 
            {"pinky_q1", deg2rad(0.0)}, {"ring_q1", deg2rad(0.0)}, 
            {"thumb_q1", deg2rad(0.0)}, {"thumb_q2", deg2rad(0.0)}
        }
    };

    RCLCPP_INFO(move_group_node->get_logger(), "Rozpoczynam test dłoni złożony z %zu punktów.", hand_trajectory.size());

    for (size_t i = 0; i < hand_trajectory.size(); ++i) {
        
        hand_group.setJointValueTarget(hand_trajectory[i]);

        MoveGroupInterface::Plan my_plan;
        bool success = (hand_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success) {
            RCLCPP_INFO(move_group_node->get_logger(), "[Punkt %zu/%zu] Planowanie udane. Zamykam/otwieram dłoń...", i + 1, hand_trajectory.size());
            hand_group.execute(my_plan);
            
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        } else {
            RCLCPP_ERROR(move_group_node->get_logger(), "[Punkt %zu/%zu] Błąd planowania dłoni", i + 1, hand_trajectory.size());
            break; 
        }
    }

    RCLCPP_INFO(move_group_node->get_logger(), "Test dłoni zakończony.");

    rclcpp::shutdown();
    spinner.join();
    return 0;
}