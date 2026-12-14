#include <algorithm>
#include <cmath>
#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "geometry_msgs/msg/twist.hpp"

class Teleop : public rclcpp::Node {
public:
    Teleop() : Node("drive_teleop") {
        pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel1", 10);
        sub_ = create_subscription<sensor_msgs::msg::Joy>(
            "/joy1", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Joy::ConstSharedPtr joy) {
                command_ = geometry_msgs::msg::Twist{};
                if (joy->axes.size() > 2 && joy->buttons.size() > 9 && joy->buttons[9] &&
                    std::isfinite(joy->axes[1]) && std::isfinite(joy->axes[2])) {
                    command_.linear.x = 0.075 * axis(joy->axes[1]);
                    command_.angular.z = 0.6 * axis(joy->axes[2]);
                }
                last_ = std::chrono::steady_clock::now();
                seen_ = true;
            });
        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
            if (!seen_ || std::chrono::steady_clock::now() - last_ > std::chrono::milliseconds(200))
                command_ = geometry_msgs::msg::Twist{};
            pub_->publish(command_);
        });
    }
private:
    static float axis(float x) { return std::abs(x) < 0.08f ? 0 : std::clamp(x, -1.0f, 1.0f); }
    geometry_msgs::msg::Twist command_;
    bool seen_ = false;
    std::chrono::steady_clock::time_point last_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Teleop>());
    rclcpp::shutdown();
}
