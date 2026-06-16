#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <map>
#include <string>
#include <cmath>

class JointStateReader : public rclcpp::Node
{
public:
    JointStateReader() : Node("joint_state_reader")
    {
        subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/isaac_joint_states", 10,
            std::bind(&JointStateReader::topic_callback, this, std::placeholders::_1)
        );
    }

private:
    inline double rad2deg(double rad) const {
        return rad * (180.0 / M_PI);
    }

    void topic_callback(const sensor_msgs::msg::JointState::SharedPtr msg) const
    {
        std::map<std::string, double> j;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            j[msg->name[i]] = msg->position[i];
        }

        RCLCPP_INFO(this->get_logger(), "RAMIE (C++ Radiany): std::vector<double> arm_pos = {%.4f, %.4f, %.4f, %.4f, %.4f, %.4f};",
            j["shoulder_pan_joint"], j["shoulder_lift_joint"], j["elbow_joint"],
            j["wrist_1_joint"], j["wrist_2_joint"], j["wrist_3_joint"]);

        RCLCPP_INFO(this->get_logger(), "DLON  (C++ Radiany): std::map<std::string, double> hand_pos = {{\"index_q1\", %.4f}, {\"middle_q1\", %.4f}, {\"pinky_q1\", %.4f}, {\"ring_q1\", %.4f}, {\"thumb_q1\", %.4f}, {\"thumb_q2\", %.4f}};",
            j["index_q1"], j["middle_q1"], j["pinky_q1"], j["ring_q1"], j["thumb_q1"], j["thumb_q2"]);

        RCLCPP_INFO(this->get_logger(), "RAMIE (CLI Stopnie): %.2f %.2f %.2f %.2f %.2f %.2f",
            rad2deg(j["shoulder_pan_joint"]), rad2deg(j["shoulder_lift_joint"]), rad2deg(j["elbow_joint"]),
            rad2deg(j["wrist_1_joint"]), rad2deg(j["wrist_2_joint"]), rad2deg(j["wrist_3_joint"]));

        RCLCPP_INFO(this->get_logger(), "DLON  (CLI Stopnie): %.2f %.2f %.2f %.2f %.2f %.2f",
            rad2deg(j["index_q1"]), rad2deg(j["middle_q1"]), rad2deg(j["pinky_q1"]), rad2deg(j["ring_q1"]), rad2deg(j["thumb_q1"]), rad2deg(j["thumb_q2"]));

        rclcpp::shutdown();
    }

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JointStateReader>());
    return 0;
}