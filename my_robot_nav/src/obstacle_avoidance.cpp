#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <cmath>
#include <vector>
#include <chrono>

class ObstacleAvoidance : public rclcpp::Node
{
public:
    ObstacleAvoidance() : Node("obstacle_avoidance")
    {
        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        
        scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", 10, std::bind(&ObstacleAvoidance::scan_callback, this, std::placeholders::_1));
        
        goal_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10, std::bind(&ObstacleAvoidance::goal_callback, this, std::placeholders::_1));

        // Initialize parameters
        has_goal_ = false;
        avoiding_obstacle_ = false;
        avoidance_direction_ = 1.0;
        min_distance_ = 0.5;
        danger_distance_ = 0.3;
        max_linear_speed_ = 0.5;
        max_angular_speed_ = 1.0;
        stuck_timeout_ = 5.0;
        stuck_recovery_turns_ = 0;
        last_position_x_ = 0.0;
        last_position_y_ = 0.0;
        last_progress_time_ = this->now();

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&ObstacleAvoidance::move_robot, this));

        start_moving();
    }

private:
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        target_pose_ = *msg;
        has_goal_ = true;
        avoiding_obstacle_ = false;
        stuck_recovery_turns_ = 0;
        RCLCPP_INFO(this->get_logger(), "New goal received: x=%.2f, y=%.2f", 
            target_pose_.pose.position.x, target_pose_.pose.position.y);
    }

    struct SectorInfo {
        float min_distance;
        bool is_blocked;
        float average_distance;
    };

    SectorInfo analyze_sector(const sensor_msgs::msg::LaserScan::SharedPtr scan, 
                            size_t start_idx, size_t end_idx) {
        SectorInfo info = {std::numeric_limits<float>::infinity(), false, 0.0};
        float sum = 0.0;
        int valid_readings = 0;

        for (size_t i = start_idx; i < end_idx; ++i) {
            if (std::isfinite(scan->ranges[i])) {
                info.min_distance = std::min(info.min_distance, scan->ranges[i]);
                sum += scan->ranges[i];
                valid_readings++;
            }
        }

        if (valid_readings > 0) {
            info.average_distance = sum / valid_readings;
        }

        info.is_blocked = (info.min_distance < min_distance_);
        return info;
    }

    void check_if_stuck(const geometry_msgs::msg::Twist& current_cmd) {
        auto now = this->now();
        double time_diff = (now - last_progress_time_).seconds();

        if (time_diff > stuck_timeout_ && current_cmd.linear.x > 0.1) {
            RCLCPP_WARN(this->get_logger(), "Robot appears to be stuck! Initiating recovery...");
            avoiding_obstacle_ = true;
            stuck_recovery_turns_++;
            
            // Change direction after multiple attempts
            if (stuck_recovery_turns_ > 2) {
                avoidance_direction_ = -avoidance_direction_;
                stuck_recovery_turns_ = 0;
            }

            last_progress_time_ = now;
        }
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
    {
        // Check for obstacles in front of the robot
        obstacle_detected_ = false;
        int front_start = scan->ranges.size() * 5 / 16;  // ~112.5 degrees
        int front_end = scan->ranges.size() * 11 / 16;   // ~247.5 degrees
        
        for (int i = front_start; i < front_end; i++) {
            if (scan->ranges[i] < min_distance_ && scan->ranges[i] > scan->range_min) {
                obstacle_detected_ = true;
                break;
            }
        }
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
    
    bool has_goal_;
    bool avoiding_obstacle_;
    double avoidance_direction_;
    geometry_msgs::msg::PoseStamped target_pose_;
    double min_distance_;
    double danger_distance_;
    double max_linear_speed_;
    double max_angular_speed_;
    double stuck_timeout_;
    rclcpp::Time last_progress_time_;
    double last_position_x_;
    double last_position_y_;
    int stuck_recovery_turns_;
    rclcpp::TimerBase::SharedPtr timer_;
    bool obstacle_detected_ = false;

    void start_moving()
    {
        auto message = geometry_msgs::msg::Twist();
        message.linear.x = 0.2;  // Forward speed
        message.angular.z = 0.0;  // No rotation
        publisher_->publish(message);
    }

    void move_robot()
    {
        auto message = geometry_msgs::msg::Twist();
        
        if (obstacle_detected_) {
            // Obstacle avoidance behavior
            message.linear.x = 0.0;
            message.angular.z = 0.5;  // Turn to avoid obstacle
        } else {
            // Normal forward movement
            message.linear.x = 0.2;
            message.angular.z = 0.0;  // Keep straight
        }
        
        publisher_->publish(message);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ObstacleAvoidance>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
} 