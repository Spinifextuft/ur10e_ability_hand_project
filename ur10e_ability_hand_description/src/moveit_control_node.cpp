#include <memory>
#include <thread>
#include <vector>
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
    auto move_group_node = rclcpp::Node::make_shared("moveit_control_node", node_options);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(move_group_node);
    std::thread spinner = std::thread([&executor]() { executor.spin(); });

    using moveit::planning_interface::MoveGroupInterface;
    MoveGroupInterface arm_group(move_group_node, "ur_manipulator");

    arm_group.setMaxVelocityScalingFactor(0.5);
    arm_group.setMaxAccelerationScalingFactor(0.5);

    std::vector<std::vector<double>> trajectory_in_degrees = {
        {0.0, -90.0, 90.0, -90.0, -90.0, 0.0},     
        {45.0, -90.0, 90.0, -90.0, -90.0, 0.0},    
        {45.0, -60.0, 110.0, -90.0, -90.0, 0.0},   
        {0.0, -90.0, 90.0, -90.0, -90.0, 0.0}      
    };

    RCLCPP_INFO(move_group_node->get_logger(), "Rozpoczynam trajektorię złożoną z %zu punktów.", trajectory_in_degrees.size());

    for (size_t i = 0; i < trajectory_in_degrees.size(); ++i) {

        std::vector<double> target_in_radians;
        for (double angle_deg : trajectory_in_degrees[i]) {
            target_in_radians.push_back(deg2rad(angle_deg)); 
        }


        arm_group.setJointValueTarget(target_in_radians);

        MoveGroupInterface::Plan my_plan;
        bool success = (arm_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success) {
            RCLCPP_INFO(move_group_node->get_logger(), "[Punkt %zu/%zu] Planowanie udane. Wykonuję...", i + 1, trajectory_in_degrees.size());
            arm_group.execute(my_plan);
            
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        } else {
            RCLCPP_ERROR(move_group_node->get_logger(), "[Punkt %zu/%zu] Błąd planowania! Przerywam trajektorię.", i + 1, trajectory_in_degrees.size());
            break; 
        }
    }

    RCLCPP_INFO(move_group_node->get_logger(), "Misja zakończona.");

    rclcpp::shutdown();
    spinner.join();
    return 0;
}