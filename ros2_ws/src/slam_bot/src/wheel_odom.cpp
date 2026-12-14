#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64_multi_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "slam_bot/odometry.hpp"

class WheelOdom : public rclcpp::Node {
public:
    WheelOdom() : Node("wheel_odom") {
        radius_ = declare_parameter("wheel_radius", 0.0367);
        track_ = declare_parameter("track_width", 0.239);
        cpr_[0] = declare_parameter("cpr_left", 3510.0);
        cpr_[1] = declare_parameter("cpr_right", 3510.0);
        for (double v : {radius_, track_, cpr_[0], cpr_[1]}) {
            if (!std::isfinite(v) || v <= 0) throw std::invalid_argument("Invalid wheel geometry or CPR");
        }
        pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        sub_ = create_subscription<std_msgs::msg::Int64MultiArray>(
            "/wheel_ticks", rclcpp::SensorDataQoS().keep_last(1),
            [this](std_msgs::msg::Int64MultiArray::ConstSharedPtr msg) { update(*msg); });
        watchdog_ = create_wall_timer(std::chrono::seconds(1), [this] {
            if (!seen_ || std::chrono::steady_clock::now() - received_ > std::chrono::seconds(1))
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No fresh wheel ticks; stop the robot and check the agent");
        });
    }
private:
    void update(const std_msgs::msg::Int64MultiArray &msg) {
        if (msg.data.size() != 4 || msg.data[2] < 0) return;
        const auto &d = msg.data;
        const auto arrival = std::chrono::steady_clock::now();
        const auto stamp = now();
        if (!seen_) {
            baseline(d, arrival);
            publish(stamp, 0, 0);
            return;
        }
        if (fault_) return;
        if (d[3] != prev_[3]) {
            fault_ = true;
            RCLCPP_ERROR(get_logger(), "ESP32 restarted: stop robot and restart mapping and odometry");
            return;
        }
        if (d[2] <= prev_[2]) return;
        const double dt = (d[2] - prev_[2]) * 1e-6;
        if (dt > 1.0 || arrival - received_ > std::chrono::seconds(1)) {
            fault_ = true;
            RCLCPP_ERROR(get_logger(), "Encoder gap too large: stop robot and restart mapping and odometry");
            return;
        }
        const double dl = slam_bot::tick_distance(static_cast<double>(d[0]) - prev_[0], radius_, cpr_[0]);
        const double dr = slam_bot::tick_distance(static_cast<double>(d[1]) - prev_[1], radius_, cpr_[1]);
        auto m = slam_bot::wheel_motion(dl, dr, track_);
        slam_bot::integrate(pose_, m);
        baseline(d, arrival);
        publish(stamp, m.distance / dt, m.angle / dt);
    }
    void baseline(const std::vector<int64_t> &d, std::chrono::steady_clock::time_point arrival) {
        for (size_t i = 0; i < 4; ++i) prev_[i] = d[i];
        received_ = arrival;
        seen_ = true;
    }
    void publish(rclcpp::Time stamp, double v, double w) {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = pose_.x;
        odom.pose.pose.position.y = pose_.y;
        odom.pose.pose.orientation.z = std::sin(pose_.yaw / 2.0);
        odom.pose.pose.orientation.w = std::cos(pose_.yaw / 2.0);
        odom.twist.twist.linear.x = v;
        odom.twist.twist.angular.z = w;
        for (int i : {0, 7, 35}) {
            odom.pose.covariance[i] = 0.05;
            odom.twist.covariance[i] = 0.05;
        }
        for (int i : {14, 21, 28}) {
            odom.pose.covariance[i] = 1e6;
            odom.twist.covariance[i] = 1e6;
        }
        geometry_msgs::msg::TransformStamped t;
        t.header = odom.header;
        t.child_frame_id = odom.child_frame_id;
        t.transform.translation.x = pose_.x;
        t.transform.translation.y = pose_.y;
        t.transform.rotation = odom.pose.pose.orientation;
        tf_->sendTransform(t);
        pub_->publish(odom);
    }
    double radius_, track_;
    double cpr_[2];
    slam_bot::Pose pose_;
    std::array<int64_t, 4> prev_{};
    bool seen_ = false, fault_ = false;
    std::chrono::steady_clock::time_point received_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Subscription<std_msgs::msg::Int64MultiArray>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr watchdog_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WheelOdom>());
    rclcpp::shutdown();
    return 0;
}
