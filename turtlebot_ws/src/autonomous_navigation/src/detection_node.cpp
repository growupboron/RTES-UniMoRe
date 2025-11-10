#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "cv_bridge/cv_bridge.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <memory>
#include <chrono>

using namespace std::chrono_literals;

class DetectionNode : public rclcpp::Node {
public:
    DetectionNode() : Node("detection_node"), marker_detected_(false), camera_info_received_(false), marker_size_(0.20) 
    {    
        // TF Buffer and Listener
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        // TF Broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        
        // Publisher for marker pose
        marker_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("marker_found", 10);
        
        // QoS settings BEST_EFFORT
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
                   .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)
                   .durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
        
        // Subscribe to camera_info
        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera_info", qos,
            std::bind(&DetectionNode::camera_info_callback, this, std::placeholders::_1));
        
        // Subscribe to image  
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw", qos,
            std::bind(&DetectionNode::image_callback, this, std::placeholders::_1));
        
        // Initialize ArUco detector
        dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_100);
        detector_params_ = cv::aruco::DetectorParameters::create();
        
        // Enhanced detection parameters for simulated environment
        detector_params_->adaptiveThreshWinSizeMin = 3;
        detector_params_->adaptiveThreshWinSizeMax = 23;
        detector_params_->adaptiveThreshWinSizeStep = 10;
        detector_params_->minMarkerPerimeterRate = 0.01;
        detector_params_->maxMarkerPerimeterRate = 4.0;
        detector_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
        detector_params_->errorCorrectionRate = 0.7; 
        
        // 4 corners of the marker
        marker_object_points_ = cv::Mat(4, 1, CV_32FC3);
        marker_object_points_.ptr<cv::Vec3f>(0)[0] = cv::Vec3f(-marker_size_/2.f, marker_size_/2.f, 0);
        marker_object_points_.ptr<cv::Vec3f>(0)[1] = cv::Vec3f(marker_size_/2.f, marker_size_/2.f, 0);
        marker_object_points_.ptr<cv::Vec3f>(0)[2] = cv::Vec3f(marker_size_/2.f, -marker_size_/2.f, 0);
        marker_object_points_.ptr<cv::Vec3f>(0)[3] = cv::Vec3f(-marker_size_/2.f, -marker_size_/2.f, 0);
        
        RCLCPP_INFO(this->get_logger(), " Detection Node initialized");
    }

private:
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr marker_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    
    cv::Ptr<cv::aruco::Dictionary> dictionary_;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
    cv::Mat cam_matrix_;
    cv::Mat dist_coeffs_;
    cv::Mat marker_object_points_;
    double marker_size_;
    bool marker_detected_;
    bool camera_info_received_;
    
    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        if (camera_info_received_) {
            return;
        }
        
        // Extract camera matrix
        cam_matrix_ = (cv::Mat_<double>(3, 3) <<
            msg->k[0], msg->k[1], msg->k[2],
            msg->k[3], msg->k[4], msg->k[5],
            msg->k[6], msg->k[7], msg->k[8]);
        dist_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
    
        
        camera_info_received_ = true;
        
        RCLCPP_INFO(this->get_logger(), " Camera calibration received!");
        RCLCPP_INFO(this->get_logger(), "   fx=%.2f, fy=%.2f", msg->k[0], msg->k[4]);
        RCLCPP_INFO(this->get_logger(), "   cx=%.2f, cy=%.2f", msg->k[2], msg->k[5]);
    }
    
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        static int frame_count = 0;
        frame_count++;
        if (frame_count % 30 == 1) {  // Logging every 30 frames
            RCLCPP_INFO(this->get_logger(), " Receiving images... (frame %d)", frame_count);
        }
        
        // Check camera calibration
        if (!camera_info_received_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                               " Waiting for camera_info...");
            return;
        }
        
        // Convert ROS image to OpenCV
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), " cv_bridge exception: %s", e.what());
            return;
        }
        
        // Detect ArUco markers
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(cv_ptr->image, dictionary_, corners, ids, detector_params_);
        
        if (ids.empty()) {
            // No markers detected - logging occasionally
            static int no_marker_count = 0;
            no_marker_count++;
            if (no_marker_count % 100 == 1) {
                RCLCPP_WARN(this->get_logger(), " No markers detected (searching...)");
            }
            return;
        }
        
        // Marker detected
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           " Detected ArUco marker ID: %d", ids[0]);
        cv::Vec3d rvec, tvec;
        
        try {
            // Using solvePnP with the manually defined object points
            bool success = cv::solvePnP(
                marker_object_points_,      
                corners[0],                  
                cam_matrix_,                 
                dist_coeffs_,               
                rvec,                       
                tvec,                       
                false,                      
                cv::SOLVEPNP_ITERATIVE     
            );
            
            if (!success) {
                RCLCPP_WARN(this->get_logger(), " solvePnP failed for marker ID %d", ids[0]);
                return;
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), " Exception in solvePnP: %s", e.what());
            return;
        }
        
        // Log pose estimation result
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Pose: tx=%.3f, ty=%.3f, tz=%.3f", tvec[0], tvec[1], tvec[2]);
        
        // Convert rotation vector to quaternion
        cv::Mat rotation_matrix;
        cv::Rodrigues(rvec, rotation_matrix);
        
        tf2::Matrix3x3 tf_rotation(
            rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1), rotation_matrix.at<double>(0, 2),
            rotation_matrix.at<double>(1, 0), rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
            rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1), rotation_matrix.at<double>(2, 2)
        );
        
        tf2::Quaternion quat;
        tf_rotation.getRotation(quat);
        
        // Create camera -> marker transform
        geometry_msgs::msg::TransformStamped t_camera_marker;
        t_camera_marker.header.stamp = msg->header.stamp;
        t_camera_marker.header.frame_id = "camera_rgb_optical_frame";
        t_camera_marker.child_frame_id = "aruco_marker";
        
        t_camera_marker.transform.translation.x = tvec[0];
        t_camera_marker.transform.translation.y = tvec[1];
        t_camera_marker.transform.translation.z = tvec[2];
        
        t_camera_marker.transform.rotation.x = quat.x();
        t_camera_marker.transform.rotation.y = quat.y();
        t_camera_marker.transform.rotation.z = quat.z();
        t_camera_marker.transform.rotation.w = quat.w();
        
        // Broadcast camera -> marker transform
        tf_broadcaster_->sendTransform(t_camera_marker);
        
        // Get map -> camera transform
        geometry_msgs::msg::TransformStamped t_map_camera;
        try {
            t_map_camera = tf_buffer_->lookupTransform(
                "map", "camera_rgb_optical_frame",
                tf2::TimePointZero, tf2::durationFromSec(0.5));
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "Could not get map->camera transform: %s", ex.what());
            return;
        }
        
        // Calculate map -> marker transform
        tf2::Transform tf_map_camera, tf_camera_marker, tf_map_marker;
        tf2::fromMsg(t_map_camera.transform, tf_map_camera);
        tf2::fromMsg(t_camera_marker.transform, tf_camera_marker);
        tf_map_marker = tf_map_camera * tf_camera_marker;
        
        // Broadcast map -> marker transform
        geometry_msgs::msg::TransformStamped t_map_marker;
        t_map_marker.header.stamp = msg->header.stamp;
        t_map_marker.header.frame_id = "map";
        t_map_marker.child_frame_id = "aruco_marker_map";
        t_map_marker.transform = tf2::toMsg(tf_map_marker);
        
        tf_broadcaster_->sendTransform(t_map_marker);
        
        // Publish marker pose (only once)
        if (!marker_detected_) {
            geometry_msgs::msg::PoseStamped pose_msg;
            pose_msg.header.stamp = msg->header.stamp;
            pose_msg.header.frame_id = "map";
            
            pose_msg.pose.position.x = t_map_marker.transform.translation.x;
            pose_msg.pose.position.y = t_map_marker.transform.translation.y;
            pose_msg.pose.position.z = t_map_marker.transform.translation.z;
            pose_msg.pose.orientation = t_map_marker.transform.rotation;
            
            marker_pub_->publish(pose_msg);
            marker_detected_ = true;
            
            RCLCPP_INFO(this->get_logger(),
                       " FIRST DETECTION! Marker in map: (%.3f, %.3f, %.3f)",
                       pose_msg.pose.position.x,
                       pose_msg.pose.position.y,
                       pose_msg.pose.position.z);
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DetectionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}