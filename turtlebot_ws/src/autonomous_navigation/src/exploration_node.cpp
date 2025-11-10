#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include <cmath>
#include <algorithm>
#include <chrono>
#include <optional>

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class ExplorationNode : public rclcpp::Node {
public:
    ExplorationNode() : Node("exploration_node"), marker_found_(false), goal_active_(false), exploration_distance_(1.5) {
        
        // Action client for Nav2
        action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
        
        // Subscriber for LaserScan
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", 10,
            std::bind(&ExplorationNode::scan_callback, this, std::placeholders::_1));
        
        // Subscriber for the detected marker pose
        marker_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "marker_found", 10,
            std::bind(&ExplorationNode::marker_callback, this, std::placeholders::_1));
        
        // TF2 for getting robot pose
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        // Timer to periodically check if we need to send a new exploration goal
        exploration_timer_ = this->create_wall_timer(
            3s, std::bind(&ExplorationNode::exploration_timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "Exploration Node initialized. Waiting for Nav2 action server...");
        
        // Wait for action server
        while (!action_client_->wait_for_action_server(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for action server.");
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Waiting for Nav2 action server...");
        }
        
        RCLCPP_INFO(this->get_logger(), "Nav2 action server available. Starting exploration!");
    }

private:
    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr marker_sub_;
    GoalHandleNavigateToPose::SharedPtr current_goal_handle_;
    rclcpp::TimerBase::SharedPtr exploration_timer_;
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    bool marker_found_;
    bool goal_active_;
    double exploration_distance_;
    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
    geometry_msgs::msg::PoseStamped::SharedPtr final_approach_pose_;
    
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // Store the latest scan for use in exploration
        latest_scan_ = msg;
    }
    
    void exploration_timer_callback() {
        // If marker is found or a goal is active, don't send new exploration goals
        if (marker_found_ || goal_active_) {
            return;
        }
        
        // Check if we have laser scan data
        if (!latest_scan_) {
            RCLCPP_WARN(this->get_logger(), "No laser scan data available yet.");
            return;
        }
        
        // Generate dynamic exploration goal based on laser scan
        auto goal_pose = generate_exploration_goal();
        
        if (goal_pose.has_value()) {
            send_new_goal(goal_pose.value());
        } else {
            RCLCPP_WARN(this->get_logger(), "Could not generate exploration goal.");
        }
    }
    
    std::optional<geometry_msgs::msg::PoseStamped> generate_exploration_goal() {
        if (!latest_scan_) {
            return std::nullopt;
        }
        
        // Get current robot pose in map frame
        geometry_msgs::msg::TransformStamped robot_transform;
        try {
            robot_transform = tf_buffer_->lookupTransform(
                "map", "base_footprint", tf2::TimePointZero, tf2::durationFromSec(0.5));
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not get robot transform: %s", ex.what());
            return std::nullopt;
        }
        
        // Extract robot position and orientation
        double robot_x = robot_transform.transform.translation.x;
        double robot_y = robot_transform.transform.translation.y;
        
        // Get robot yaw from quaternion
        tf2::Quaternion q(
            robot_transform.transform.rotation.x,
            robot_transform.transform.rotation.y,
            robot_transform.transform.rotation.z,
            robot_transform.transform.rotation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, robot_yaw;
        m.getRPY(roll, pitch, robot_yaw);
        
        // Furthest laser reading within valid range
        double max_range = 0.0;
        int max_range_index = -1;
        
        for (size_t i = 0; i < latest_scan_->ranges.size(); i++) {
            float range = latest_scan_->ranges[i];
            
            // Check if reading is valid
            if (range > latest_scan_->range_min &&
                range < latest_scan_->range_max &&
                !std::isinf(range) &&
                !std::isnan(range)) {
                
                // Prefer readings in forward-facing directions (front 120 degrees)
                double angle = latest_scan_->angle_min + i * latest_scan_->angle_increment;
                
                // Weight readings based on how forward-facing they are
                double forward_weight = std::cos(angle);
                if (forward_weight < 0) forward_weight = 0.3; // Still consider side/back readings
                
                double weighted_range = range * (0.5 + 0.5 * forward_weight);
                
                if (weighted_range > max_range) {
                    max_range = weighted_range;
                    max_range_index = i;
                }
            }
        }
        
        if (max_range_index == -1 || max_range < 0.5) {
            RCLCPP_WARN(this->get_logger(), "No valid laser readings for exploration.");
            return std::nullopt;
        }
        
        // Calculate the angle to the furthest point in base_link frame
        double angle_to_target = latest_scan_->angle_min +
                                max_range_index * latest_scan_->angle_increment;
        
        // Convert to map frame
        double target_angle_map = robot_yaw + angle_to_target;
        
        // Get the actual range at the chosen index
        double actual_range = latest_scan_->ranges[max_range_index];
        
        // Clamp the goal distance. Go exploration_distance_ meters OR 90% of the actual range, whichever is smaller
        double safe_range = actual_range * 0.9;
        double goal_distance = std::min(exploration_distance_, safe_range);

        RCLCPP_INFO(this->get_logger(), "Selected scan range: %.2f. Clamped goal distance: %.2f", actual_range, goal_distance);

        // Set goal at the new clamped distance
        double goal_x = robot_x + goal_distance * std::cos(target_angle_map);
        double goal_y = robot_y + goal_distance * std::sin(target_angle_map);
        
        // Create goal pose
        geometry_msgs::msg::PoseStamped goal_pose;
        goal_pose.header.frame_id = "map";
        goal_pose.header.stamp = this->now();
        goal_pose.pose.position.x = goal_x;
        goal_pose.pose.position.y = goal_y;
        goal_pose.pose.position.z = 0.0;
        
        // Set orientation towards the target
        tf2::Quaternion goal_quat;
        goal_quat.setRPY(0, 0, target_angle_map);
        goal_pose.pose.orientation.x = goal_quat.x();
        goal_pose.pose.orientation.y = goal_quat.y();
        goal_pose.pose.orientation.z = goal_quat.z();
        goal_pose.pose.orientation.w = goal_quat.w();
        
        RCLCPP_INFO(this->get_logger(),
                   "Generated exploration goal: (%.2f, %.2f) towards angle %.2f rad",
                   goal_x, goal_y, target_angle_map);
        
        return goal_pose;
    }
    
    void marker_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        if (marker_found_) {
            return; // Already found and navigating to it
        }
        
        RCLCPP_INFO(this->get_logger(),
                   "MARKER FOUND at (%.2f, %.2f)! Stopping exploration.",
                   msg->pose.position.x, msg->pose.position.y);
        
        marker_found_ = true;
        
        // Create the approach pose
        auto approach_pose = std::make_shared<geometry_msgs::msg::PoseStamped>();
        approach_pose->header.frame_id = "map";
        approach_pose->header.stamp = this->now();
        
        // Send the marker's pose directly
        // Nav2 will automatically plan a path to the closest reachable point.
        // Setting the orientation to face the marker.

        // 1. Get Marker Pose (from the message)
        double marker_x = msg->pose.position.x;
        double marker_y = msg->pose.position.y;

        // 2. Get Robot's Current Pose (for orientation only)
        geometry_msgs::msg::TransformStamped robot_transform;
        double robot_x, robot_y;
        try {
            robot_transform = tf_buffer_->lookupTransform(
                "map", "base_footprint", tf2::TimePointZero, tf2::durationFromSec(0.5));
            robot_x = robot_transform.transform.translation.x;
            robot_y = robot_transform.transform.translation.y;
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not get robot transform for orientation: %s. Using marker orientation.", ex.what());
            final_approach_pose_ = msg; // just use the marker's own pose
            if (current_goal_handle_) {
                auto cancel_future = action_client_->async_cancel_goal(current_goal_handle_);
                RCLCPP_INFO(this->get_logger(), "Cancelling current exploration goal.");
            } else {
                 RCLCPP_INFO(this->get_logger(), "No exploration goal active. Navigating directly to marker.");
                 goal_active_ = false;
                 send_new_goal(*final_approach_pose_);
                 final_approach_pose_ = nullptr;
            }
            return;
        }

        // 3. Calculate the angle from the robot to the marker
        //    This determines the "line of approach"
        double dx = marker_x - robot_x;
        double dy = marker_y - robot_y;
        double angle_to_marker = std::atan2(dy, dx);
        double approach_distance = 0.1; // Stop 0.1 meters in front of the marker

        // 4. Calculate the goal position (0.1m away from the marker, on the line connecting them)
        approach_pose->pose.position.x = marker_x - approach_distance * std::cos(angle_to_marker);
        approach_pose->pose.position.y = marker_y - approach_distance * std::sin(angle_to_marker);
        approach_pose->pose.position.z = 0.0; 

        // 5. Calculate the goal orientation (make the robot face the marker)
        //    The robot's orientation should be the angle from its new goal position *towards* the marker.
        tf2::Quaternion goal_quat;
        goal_quat.setRPY(0, 0, angle_to_marker);
        approach_pose->pose.orientation = tf2::toMsg(goal_quat);
        
        // Store the final pose
        final_approach_pose_ = approach_pose;
                
        // Only cancel the goal
        if (current_goal_handle_) {
            auto cancel_future = action_client_->async_cancel_goal(current_goal_handle_);
            RCLCPP_INFO(this->get_logger(), "Cancelling current exploration goal.");
        } else {
             // No goal was active, so just send the approach goal
             RCLCPP_INFO(this->get_logger(), "No exploration goal active. Navigating directly to marker.");
             goal_active_ = false; // Reset flag
             send_new_goal(*final_approach_pose_);
             final_approach_pose_ = nullptr; // Clear pose
        }
    }

    void send_new_goal(const geometry_msgs::msg::PoseStamped& pose) {
        if (goal_active_) {
            RCLCPP_INFO(this->get_logger(), "Goal already active, skipping new goal.");
            return;
        }
        
        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose = pose;
        
        RCLCPP_INFO(this->get_logger(),
                   "Sending navigation goal: (%.2f, %.2f)",
                   pose.pose.position.x, pose.pose.position.y);
        
        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        
        send_goal_options.goal_response_callback =
            std::bind(&ExplorationNode::goal_response_callback, this, std::placeholders::_1);
        
        send_goal_options.result_callback =
            std::bind(&ExplorationNode::result_callback, this, std::placeholders::_1);
        
        goal_active_ = true;
        action_client_->async_send_goal(goal_msg, send_goal_options);
    }
    
    void goal_response_callback(std::shared_future<GoalHandleNavigateToPose::SharedPtr> future) {
        auto goal_handle = future.get();
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by Nav2 server");
            goal_active_ = false;
        } else {
            current_goal_handle_ = goal_handle;
            RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2 server");
        }
    }
    
    void result_callback(const GoalHandleNavigateToPose::WrappedResult& result) {
        goal_active_ = false;
        current_goal_handle_ = nullptr; // Clear the handle
        
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "Navigation goal succeeded!");
                if (marker_found_ && !final_approach_pose_) {
                    RCLCPP_INFO(this->get_logger(), "Reached marker position. Mission complete!");
                }
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Navigation goal was aborted");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_INFO(this->get_logger(), "Navigation goal was canceled");
                
                // If the goal was canceled because we found the marker, send the new goal now
                if (marker_found_ && final_approach_pose_) {
                    RCLCPP_INFO(this->get_logger(), "Exploration canceled. Navigating to marker approach pose.");
                    send_new_goal(*final_approach_pose_);
                    final_approach_pose_ = nullptr; // Clear the stored pose so we don't send it again
                }
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                break;
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExplorationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}