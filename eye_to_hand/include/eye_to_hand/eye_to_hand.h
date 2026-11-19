#ifndef EYE_TO_HAND_H
#define EYE_TO_HAND_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>
#include <cv_bridge/cv_bridge.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>

class EyeToHand : public rclcpp::Node
{
public:
    EyeToHand();
    ~EyeToHand() = default;
private:
    void cameraInfoCallback(sensor_msgs::msg::CameraInfo::SharedPtr msg);
    void imageCallback(sensor_msgs::msg::Image::SharedPtr msg);

    static constexpr int NUM_IMAGES = 88;
    cv::Size board_size_ = {8, 6};
    double square_size_ = 0.0285;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    cv::Mat K_, D_;
    std::vector<cv::Point3f> pattern_points_;
    std::vector<cv::Mat> R_gripper_base_, t_gripper_base_;
    std::vector<cv::Mat> R_cam_pattern_, t_cam_pattern_;
    bool finished_{false};
};
#endif