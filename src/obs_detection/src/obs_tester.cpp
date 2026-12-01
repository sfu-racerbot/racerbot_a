#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ObsTesterNode : public rclcpp::Node
{
public:
    ObsTesterNode() : Node("obs_tester_node")
    {
        this->declare_parameter("max_obstacle_distance", 10.0);
        this->declare_parameter("obstacle_edge_jump", 0.5);
        this->declare_parameter("car_width_extended", 0.55);
        this->declare_parameter("tracking_width", 0.95);
        this->declare_parameter("obstacle_max_width", 0.8);
        this->declare_parameter("obstacle_hold_frames", 25);

        max_dist_ = this->get_parameter("max_obstacle_distance").as_double();
        edge_jump_ = this->get_parameter("obstacle_edge_jump").as_double();
        lane_width_ = this->get_parameter("car_width_extended").as_double();
        track_width_ = this->get_parameter("tracking_width").as_double();
        max_width_ = this->get_parameter("obstacle_max_width").as_double();
        hold_frames_ = this->get_parameter("obstacle_hold_frames").as_int();

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", 10, std::bind(&ObsTesterNode::scan_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "obs_tester started - drive with teleop to test detection");
    }

private:
    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
    {
        if (msg->ranges.empty())
            return;

        const int n = static_cast<int>(msg->ranges.size());
        std::vector<float> ranges(n);
        for (int i = 0; i < n; ++i)
        {
            float r = msg->ranges[i];
            if (!std::isfinite(r) || r <= 0.05f)
            {
                r = static_cast<float>(max_dist_);
            }
            ranges[i] = std::clamp(r, 0.0f, static_cast<float>(max_dist_));
        }

        // widen corridor once an obstacle is already acquired
        double active_half_w = (hold_counter_ > 0 ? track_width_ : lane_width_) * 0.5;
        int closest_idx = -1;
        float min_r = std::numeric_limits<float>::max();

        for (int i = 0; i < n; ++i)
        {
            double ang = msg->angle_min + msg->angle_increment * i;
            if (std::abs(ang) > M_PI / 2.0)
                continue;
            double y = ranges[i] * std::sin(ang);
            if (std::abs(y) <= active_half_w && ranges[i] < min_r)
            {
                min_r = ranges[i];
                closest_idx = i;
            }
        }

        bool detected_now = false;
        double obs_dist = -1.0;
        double obs_ang_deg = 0.0;

        if (closest_idx != -1 && min_r < static_cast<float>(max_dist_))
        {
            double ang = msg->angle_min + msg->angle_increment * closest_idx;
            double cx = min_r * std::cos(ang);
            double cy = min_r * std::sin(ang);

            // keep tracking close obstacle until it clears behind the lidar
            if (tracked_xy_.has_value() &&
                std::hypot(cx - tracked_xy_->first, cy - tracked_xy_->second) < 0.6 &&
                cx > -0.25)
            {
                detected_now = true;
            }
            else
            {
                auto find_edge = [&](int dir) -> int
                {
                    for (int i = closest_idx; i + dir >= 0 && i + dir < n; i += dir)
                    {
                        if (ranges[i + dir] - ranges[i] > static_cast<float>(edge_jump_))
                            return i;
                    }
                    return -1;
                };
                int left = find_edge(1);
                int right = find_edge(-1);
                if (left >= 0 && right >= 0)
                {
                    double y_l = ranges[left] * std::sin(msg->angle_min + msg->angle_increment * left);
                    double y_r = ranges[right] * std::sin(msg->angle_min + msg->angle_increment * right);
                    if ((y_l - y_r) <= max_width_)
                    {
                        detected_now = true;
                    }
                }
            }

            if (detected_now)
            {
                tracked_xy_ = {cx, cy};
                hold_counter_ = hold_frames_;
                obs_dist = min_r;
                obs_ang_deg = ang * 180.0 / M_PI;
            }
        }

        if (!detected_now && hold_counter_ > 0)
        {
            --hold_counter_;
            if (hold_counter_ == 0)
            {
                tracked_xy_ = std::nullopt;
            }
            else if (closest_idx != -1)
            {
                obs_dist = min_r;
                obs_ang_deg = (msg->angle_min + msg->angle_increment * closest_idx) * 180.0 / M_PI;
            }
        }

        if (hold_counter_ > 0)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,
                                 "OBSTACLE: YES | dist: %.2f m | angle: %+.1f deg | hold: %d",
                                 obs_dist, obs_ang_deg, hold_counter_);
        }
        else
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                                 "OBSTACLE: NO  | dist: ---");
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    std::optional<std::pair<double, double>> tracked_xy_;
    int hold_counter_ = 0;

    double max_dist_;
    double edge_jump_;
    double lane_width_;
    double track_width_;
    double max_width_;
    int hold_frames_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObsTesterNode>());
    rclcpp::shutdown();
    return 0;
}