#include <eye_to_hand/eye_to_hand.h>

EyeToHand::EyeToHand() : Node("eye_to_hand")
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    for (int row = 0; row < board_size_.height; ++row)
        for (int col = 0; col < board_size_.width; ++col)
            pattern_points_.emplace_back(col * square_size_, row * square_size_, 0.0f);

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera_info", 10,
        std::bind(&EyeToHand::cameraInfoCallback, this, std::placeholders::_1));

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", 10,
        std::bind(&EyeToHand::imageCallback, this, std::placeholders::_1));
}

void EyeToHand::cameraInfoCallback(sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    K_ = cv::Mat(3, 3, CV_64F, msg->k.data()).clone();
    D_ = cv::Mat(msg->d).clone();
}

void EyeToHand::imageCallback(sensor_msgs::msg::Image::SharedPtr msg)
{
    if (finished_ || K_.empty()) return;

    try
    {
        // Use the image timestamp, not the latest robot pose.
        auto tf = tf_buffer_->lookupTransform(
            "end_effector", "base_link", rclcpp::Time(msg->header.stamp));

        cv::Mat image = cv_bridge::toCvCopy(msg, "bgr8")->image;
        cv::Mat gray;
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

        std::vector<cv::Point2f> corners;
        if (!cv::findChessboardCorners(gray, board_size_, corners)) return;

        cv::Mat rvec, tvec, R_cam_pattern;
        if (!cv::solvePnP(pattern_points_, corners, K_, D_, rvec, tvec)) return;
        cv::Rodrigues(rvec, R_cam_pattern);

        Eigen::Isometry3d T = tf2::transformToEigen(tf);
        cv::Mat R_gripper_base, t_gripper_base;
        Eigen::Vector3d t = T.translation();
        Eigen::Matrix3d r = T.rotation();
        cv::eigen2cv(t, t_gripper_base);
        cv::eigen2cv(r, R_gripper_base);

        // Append only after BOTH camera pose and robot pose succeed.
        R_cam_pattern_.push_back(R_cam_pattern);
        t_cam_pattern_.push_back(tvec);
        R_gripper_base_.push_back(R_gripper_base);
        t_gripper_base_.push_back(t_gripper_base);

        RCLCPP_INFO(get_logger(), "Collected %zu/%d", R_cam_pattern_.size(), NUM_IMAGES);

        if (R_cam_pattern_.size() == NUM_IMAGES)
        {
            finished_ = true;
            cv::Mat R_base_cam, t_base_cam;
            cv::calibrateHandEye(R_gripper_base_, t_gripper_base_,
                                 R_cam_pattern_, t_cam_pattern_,
                                 R_base_cam, t_base_cam, cv::CALIB_HAND_EYE_PARK);
            std::cout << "R_base_cam:\n" << R_base_cam
                      << "\nt_base_cam (m):\n" << t_base_cam << std::endl;
        }
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_WARN(get_logger(), "Skipping image (TF unavailable): %s", ex.what());
    }
    catch (const cv::Exception & ex)
    {
        RCLCPP_ERROR(get_logger(), "OpenCV error: %s", ex.what());
    }
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EyeToHand>());
    rclcpp::shutdown();
    return 0;
}

