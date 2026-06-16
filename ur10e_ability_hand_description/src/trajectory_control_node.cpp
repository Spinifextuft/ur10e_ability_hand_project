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

enum class TargetType { ARM, HAND };

struct SequenceStep {
    std::string name;
    TargetType type;
    std::vector<double> arm_target;
    std::map<std::string, double> hand_target;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("trajectory_control_node", node_options);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner = std::thread([&executor]() { executor.spin(); });

    using moveit::planning_interface::MoveGroupInterface;
    MoveGroupInterface arm_group(node, "ur_manipulator");
    MoveGroupInterface hand_group(node, "ability_hand");

    arm_group.setMaxVelocityScalingFactor(0.5);
    arm_group.setMaxAccelerationScalingFactor(0.5);
    hand_group.setMaxVelocityScalingFactor(0.5);
    hand_group.setMaxAccelerationScalingFactor(0.5);

    std::vector<double> arm_home = {deg2rad(0.0), deg2rad(-90.0), deg2rad(90.0), deg2rad(0.0), deg2rad(0.0), deg2rad(0.0)};
    std::vector<double> arm_frontof_box1 = {0.7419, -1.1074, 1.6356, -0.4669, 0.4001, 4.6302};
    std::vector<double> arm_pick_box1 = {0.7475, -0.7483, 1.0279, -0.2185, 0.4059, 4.6298};
    std::vector<double> arm_over_box1 = {0.7546, -0.8031, 0.7604, 0.1041, 0.4132, 4.6299};
    std::vector<double> arm_over_box1_rotated = {0.7545, -0.8030, 0.7604, 0.1041, 0.4135, 3.1506};
    std::vector<double> arm_work_point1 = {0.1010, -1.0116, 0.6190, 1.5767, 1.4738, 1.3463};
    std::vector<double> arm_work_point2 = {-0.0248, -1.1831, 1.3649, 3.0051, 0.3774, -0.4379};
    std::vector<double> arm_work_point3 = {-2.9757, -1.1491, 1.3066, 2.9096, 0.1924, 0.0161};
    std::vector<double> arm_work_point4 = {-4.5158, -1.2896, 1.2514, -2.3903, 0.4507, -0.9886};
    std::vector<double> arm_work_point5 = {-4.4505, -1.1587, 0.6643, -1.2609, 5.3534, 4.4900};
    std::vector<double> arm_work_point6 = {-4.4257, -0.9003, 0.3973, -1.2701, 5.3487, 4.5201};
    std::vector<double> arm_over_box2 = {-2.8426, -1.3153, 1.3824, 2.5667, 6.2563, 2.1012};
    std::vector<double> arm_put_box2 = {-2.8363, -1.1738, 1.7700, 2.1313, 6.2506, 2.0066};
    std::vector<double> arm_frontof_box2 = {-2.8883, -1.4356, 1.6938, 0.2797, 6.2575, 4.1960};

    std::map<std::string, double> hand_open = {
        {"index_q1", deg2rad(0.0)}, {"middle_q1", deg2rad(0.0)}, 
        {"pinky_q1", deg2rad(0.0)}, {"ring_q1", deg2rad(0.0)}, 
        {"thumb_q1", deg2rad(0.0)}, {"thumb_q2", deg2rad(0.0)}
    };
    std::map<std::string, double> hand_pinch_open = {{"index_q1", 0.6073}, {"middle_q1", 0.0002}, {"pinky_q1", 0.0001}, {"ring_q1", 0.0001}, {"thumb_q1", -1.5708}, {"thumb_q2", 0.0000}};
    std::map<std::string, double> hand_pinch_closed = {{"index_q1", 0.8855}, {"middle_q1", 0.0447}, {"pinky_q1", 0.0134}, {"ring_q1", 0.0285}, {"thumb_q1", -1.5671}, {"thumb_q2", 0.2534}};

    std::vector<SequenceStep> sequence = {
        {"Go to Home", TargetType::ARM, arm_home, {}},
        {"Open Hand", TargetType::HAND, {}, hand_open},
        {"Go in front of box1", TargetType::ARM, arm_frontof_box1, {}},
        {"Pinch open hand", TargetType::HAND, {}, hand_pinch_open},
        {"Pick Forceps", TargetType::ARM, arm_pick_box1, {}},
        {"Hand Pinch Closed", TargetType::HAND, {}, hand_pinch_closed},
        {"Over Forceps", TargetType::ARM, arm_over_box1, {}},
        {"Rotate hand", TargetType::ARM, arm_over_box1_rotated, {}},
        {"Go to Work Point 1", TargetType::ARM, arm_work_point1, {}},
        {"Go to Work Point 2", TargetType::ARM, arm_work_point2, {}},
        {"Go to Work Point 3", TargetType::ARM, arm_work_point3, {}},
        {"Go to Work Point 4", TargetType::ARM, arm_work_point4, {}},
        {"Go to Work Point 5", TargetType::ARM, arm_work_point5, {}},
        {"Go to Work Point 6", TargetType::ARM, arm_work_point6, {}},
        {"Go over box2", TargetType::ARM, arm_over_box2, {}},
        {"Put down Forceps", TargetType::ARM, arm_put_box2, {}},
        {"Pinch open hand", TargetType::HAND, {}, hand_pinch_open},
        {"Back the hand", TargetType::ARM, arm_frontof_box2, {}},
        {"Open Hand", TargetType::HAND, {}, hand_open},
        {"Go to Home", TargetType::ARM, arm_home, {}},
    };

    for (const auto& step : sequence) {
        MoveGroupInterface::Plan plan;
        bool success = false;

        if (step.type == TargetType::ARM) {
            arm_group.setJointValueTarget(step.arm_target);
            success = (arm_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
            if (success) {
                RCLCPP_INFO(node->get_logger(), "Wykonywanie: %s", step.name.c_str());
                arm_group.execute(plan);
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
        } else if (step.type == TargetType::HAND) {
            hand_group.setJointValueTarget(step.hand_target);
            success = (hand_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
            if (success) {
                RCLCPP_INFO(node->get_logger(), "Wykonywanie: %s", step.name.c_str());
                hand_group.execute(plan);
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            }
        }

        if (!success) {
            RCLCPP_ERROR(node->get_logger(), "Blad podczas kroku: %s", step.name.c_str());
            break;
        }
    }

    rclcpp::shutdown();
    spinner.join();
    return 0;
}