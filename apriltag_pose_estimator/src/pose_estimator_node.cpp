#include "apriltag_pose_estimator/pose_estimator_node.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>

namespace apriltag_pose_estimator {

// ========================================================================
//  LIFECYCLE  -  called by main
// ========================================================================
PoseEstimatorNode::PoseEstimatorNode()
    : Node("pose_estimator_node"),
      camera_info_received_(false) {
    // 1. Declare common AprilTag parameters
    this->declare_parameter("tag_size", 0.02778);
    this->declare_parameter("tag_family", "tagStandard41h12");
    this->declare_parameter("publish_detection_image", false);
    this->declare_parameter("show_service_result_window", false);
    this->declare_parameter("display_width", 0);
    this->declare_parameter("display_height", 0);

    // 2. Declare input topics
    this->declare_parameter("camera_topic", "/camera/color/image_raw");
    this->declare_parameter("camera_info_topic", "/camera/color/camera_info");
    this->declare_parameter("camera_frame", "camera_color_optical_frame");
    this->declare_parameter("use_distortion_from_camera_info", false);

    // 3. Declare output topics (default ~/<topic>)
    this->declare_parameter("tag_detection_topic", "~/tag_detections");
    this->declare_parameter("target_poses_topic", "~/target_poses");
    this->declare_parameter("group_names_topic", "~/group_names");
    this->declare_parameter("group_status_topic", "~/group_status");
    this->declare_parameter("detection_image_topic", "~/detection_image");

    // 4. Declare service names
    this->declare_parameter("target_point_pose_service", "~/target_point_pose");

    // 5. Read common parameters
    tag_size_                        = this->get_parameter("tag_size").as_double();
    tag_family_                      = this->get_parameter("tag_family").as_string();
    publish_detection_image_         = this->get_parameter("publish_detection_image").as_bool();
    show_service_result_window_      = this->get_parameter("show_service_result_window").as_bool();
    display_width_                   = this->get_parameter("display_width").as_int();
    display_height_                  = this->get_parameter("display_height").as_int();
    camera_topic_                    = this->get_parameter("camera_topic").as_string();
    camera_info_topic_               = this->get_parameter("camera_info_topic").as_string();
    camera_frame_                    = this->get_parameter("camera_frame").as_string();
    use_distortion_from_camera_info_ = this->get_parameter("use_distortion_from_camera_info").as_bool();
    tag_detection_topic_             = this->get_parameter("tag_detection_topic").as_string();
    target_poses_topic_              = this->get_parameter("target_poses_topic").as_string();
    group_names_topic_               = this->get_parameter("group_names_topic").as_string();
    group_status_topic_              = this->get_parameter("group_status_topic").as_string();
    detection_image_topic_           = this->get_parameter("detection_image_topic").as_string();
    target_point_pose_service_       = this->get_parameter("target_point_pose_service").as_string();

    // 6. Read group parameters
    parseGroupsFromParams();
    if (!rclcpp::ok()) {
        return;
    }

    // 7. Start OpenCV GUI thread only for the result window
    if (show_service_result_window_) {
        try {
            cv::startWindowThread();
        } catch (const cv::Exception& e) {
            RCLCPP_WARN(this->get_logger(), "OpenCV GUI unavailable: %s", e.what());
        }
    }

    // 8. Create detector
    detector_ = std::make_unique<AprilTagDetector>(tag_family_, tag_size_);

    // 9. Create subscribers
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        camera_topic_,
        10,
        std::bind(&PoseEstimatorNode::imageCallback, this, std::placeholders::_1));
    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_,
        10,
        std::bind(&PoseEstimatorNode::cameraInfoCallback, this, std::placeholders::_1));

    // 10. Create publishers (group_names latched)
    tag_detection_pub_ = this->create_publisher<apriltag_pose_estimator_msgs::msg::TagDetection>(
        tag_detection_topic_, 10);
    target_poses_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
        target_poses_topic_, 10);
    auto latched_qos  = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    group_names_pub_  = this->create_publisher<std_msgs::msg::String>(group_names_topic_, latched_qos);
    group_status_pub_ = this->create_publisher<std_msgs::msg::UInt8MultiArray>(group_status_topic_, 10);
    detection_image_pub_ =
        this->create_publisher<sensor_msgs::msg::Image>(detection_image_topic_, 10);

    // 11. Create services
    target_point_pose_server_ = this->create_service<apriltag_pose_estimator_msgs::srv::TargetPointPose>(
        target_point_pose_service_,
        std::bind(&PoseEstimatorNode::targetPointPoseServiceCallback,
                  this,
                  std::placeholders::_1,
                  std::placeholders::_2));
    set_marker_groups_server_ = this->create_service<apriltag_pose_estimator_msgs::srv::SetMarkerGroups>(
        "~/set_marker_groups",
        std::bind(&PoseEstimatorNode::setMarkerGroupsServiceCallback,
                  this,
                  std::placeholders::_1,
                  std::placeholders::_2));

    // 12. Initialize per-group state
    dist_coeffs_ = cv::Mat::zeros(5, 1, CV_64F);
    {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        resetGroupState();
    }

    // 13. Publish latched group_names
    publishGroupNamesLatched();

    // 14. Log configuration
    RCLCPP_INFO(this->get_logger(), "AprilTag Pose Estimator initialized");
    logGroups();
    RCLCPP_INFO(this->get_logger(), "  Service: %s", target_point_pose_service_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Service: %s", set_marker_groups_server_->get_service_name());
    RCLCPP_INFO(this->get_logger(), "  publish_detection_image: %s",
                publish_detection_image_ ? "true" : "false");
}

// ========================================================================
//  ROS CALLBACKS  -  called by the executor
// ========================================================================
// ----------------- Subscribers -----------------
void PoseEstimatorNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    // [Guard]
    if (!camera_info_received_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Camera info not received yet");
        return;
    }

    // 1. Convert ROS image to OpenCV
    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    cv::Mat cv_image  = cv_ptr->image;
    cv::Mat vis_image = cv_image.clone();

    geometry_msgs::msg::PoseArray pose_array_msg;
    pose_array_msg.header.stamp    = msg->header.stamp;
    pose_array_msg.header.frame_id = camera_frame_;

    std_msgs::msg::UInt8MultiArray status_msg;

    {
        std::lock_guard<std::mutex> lock(detection_mutex_);

        // 2. Detect AprilTags (single pass, group-agnostic)
        std::vector<TagDetection> all_tags = detector_->detect(cv_image, camera_matrix_, dist_coeffs_);

        // 3. Log detected IDs only when changed
        std::vector<int> detected_ids;
        detected_ids.reserve(all_tags.size());
        for (const auto& tag : all_tags) {
            detected_ids.push_back(tag.id);
        }
        std::sort(detected_ids.begin(), detected_ids.end());
        if (detected_ids != last_detected_ids_) {
            std::ostringstream ids_ss;
            for (size_t i = 0; i < detected_ids.size(); i++) {
                if (i)
                    ids_ss << ", ";
                ids_ss << detected_ids[i];
            }
            RCLCPP_INFO(this->get_logger(), "Detected %zu tags: [%s]",
                        detected_ids.size(), ids_ss.str().c_str());
            last_detected_ids_ = detected_ids;
        }

        // 4. Estimate each group
        if (group_names_.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "No marker groups defined: set group_names or call ~/set_marker_groups");
        }
        status_msg.data.reserve(group_names_.size());
        for (const auto& name : group_names_) {
            const auto& cfg     = group_configs_.at(name);
            auto&       est     = estimators_.at(name);
            auto&       last_v  = latest_valid_per_group_[name];
            auto&       last_r  = latest_rvec_per_group_[name];
            auto&       last_t  = latest_tvec_per_group_[name];
            auto&       last_xf = latest_base_transform_per_group_[name];

            // [Group tags]
            std::vector<TagDetection> group_tags;
            group_tags.reserve(cfg.marker_ids.size());
            for (const auto& tag : all_tags) {
                for (auto id : cfg.marker_ids) {
                    if (tag.id == static_cast<int>(id)) {
                        group_tags.push_back(tag);
                        break;
                    }
                }
            }

            // [Estimate]
            Eigen::Matrix4f base_xf = Eigen::Matrix4f::Identity();
            cv::Mat         rvec    = cv::Mat::zeros(3, 1, CV_64F);
            cv::Mat         tvec    = cv::Mat::zeros(3, 1, CV_64F);
            const bool      ok      = !group_tags.empty()
                                          ? est->estimate(group_tags, vis_image, rvec, tvec, base_xf)
                                          : false;

            if (ok) {
                last_v  = true;
                last_r  = rvec;
                last_t  = tvec;
                last_xf = base_xf;
                pose_array_msg.poses.push_back(matrixToPose(base_xf));
                status_msg.data.push_back(1);
            } else {
                last_v = false;
                pose_array_msg.poses.push_back(makeNanPose());
                status_msg.data.push_back(0);
            }
        }

        // 5. Cache vis_image for the service result window
        latest_vis_image_ = vis_image.clone();
        latest_timestamp_ = msg->header.stamp;

        // 6. Publish tag_detection of the first group
        if (!group_names_.empty()) {
            publishTagDetection(group_names_.front());
        }
    }

    // 7. Publish poses and status (empty with zero groups)
    target_poses_pub_->publish(pose_array_msg);
    group_status_pub_->publish(status_msg);

    // 8. Publish overlay image only when subscribed
    if (publish_detection_image_ && detection_image_pub_->get_subscription_count() > 0) {
        std_msgs::msg::Header header;
        header.stamp    = msg->header.stamp;
        header.frame_id = camera_frame_;
        auto img_msg    = cv_bridge::CvImage(header, "bgr8", vis_image).toImageMsg();
        detection_image_pub_->publish(*img_msg);
    }
}

void PoseEstimatorNode::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    // [Guard]
    if (camera_info_received_) {
        return;
    }

    // 1. Extract camera matrix
    camera_matrix_                  = cv::Mat::eye(3, 3, CV_64F);
    camera_matrix_.at<double>(0, 0) = msg->k[0];
    camera_matrix_.at<double>(1, 1) = msg->k[4];
    camera_matrix_.at<double>(0, 2) = msg->k[2];
    camera_matrix_.at<double>(1, 2) = msg->k[5];

    // 2. Extract distortion coefficients
    if (!msg->d.empty()) {
        dist_coeffs_ = cv::Mat(msg->d.size(), 1, CV_64F);
        for (size_t i = 0; i < msg->d.size(); i++) {
            dist_coeffs_.at<double>(i, 0) = msg->d[i];
        }
    }

    // 3. Create estimators for the current groups
    {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        buildEstimators();
        camera_info_received_ = true;
    }

    RCLCPP_INFO(this->get_logger(), "Camera info received");
    RCLCPP_INFO(this->get_logger(), "  fx: %.2f, fy: %.2f",
                camera_matrix_.at<double>(0, 0), camera_matrix_.at<double>(1, 1));
    RCLCPP_INFO(this->get_logger(), "  cx: %.2f, cy: %.2f",
                camera_matrix_.at<double>(0, 2), camera_matrix_.at<double>(1, 2));
    RCLCPP_INFO(this->get_logger(), "  Estimators created: %zu", estimators_.size());
}

// ----------------- Services -----------------
void PoseEstimatorNode::targetPointPoseServiceCallback(
    std::shared_ptr<apriltag_pose_estimator_msgs::srv::TargetPointPose::Request>  request,
    std::shared_ptr<apriltag_pose_estimator_msgs::srv::TargetPointPose::Response> response) {
    std::lock_guard<std::mutex> lock(detection_mutex_);

    // [Guard]
    if (group_names_.empty()) {
        response->success = false;
        response->message = "No marker groups defined";
        RCLCPP_WARN(this->get_logger(), "Service: no marker groups defined");
        return;
    }

    // 1. Resolve group (empty group_name means the first group)
    std::string group = request->group_name;
    if (group.empty()) {
        group = group_names_.front();
    }
    auto cfg_it = group_configs_.find(group);
    if (cfg_it == group_configs_.end()) {
        response->success = false;
        response->message = "Unknown group_name: '" + group + "'";
        RCLCPP_WARN(this->get_logger(), "Service: unknown group '%s'", group.c_str());
        return;
    }

    // 2. Show result window when enabled
    if (show_service_result_window_ && !latest_vis_image_.empty()) {
        const char* display_env         = std::getenv("DISPLAY");
        const char* wayland_display_env = std::getenv("WAYLAND_DISPLAY");
        const bool  has_gui_session =
            (display_env != nullptr && display_env[0] != '\0') ||
            (wayland_display_env != nullptr && wayland_display_env[0] != '\0');

        if (!has_gui_session) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "show_service_result_window=true but no GUI session.");
        } else {
            try {
                cv::Mat        display_image = latest_vis_image_.clone();
                const cv::Mat& rvec_ref      = latest_rvec_per_group_[group];
                const cv::Mat& tvec_ref      = latest_tvec_per_group_[group];

                int                        txt_y    = 40;
                std::array<std::string, 3> t_labels = {"tx", "ty", "tz"};
                for (int i = 0; i < 3; i++) {
                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "%s: %.4f m", t_labels[i].c_str(),
                                  tvec_ref.at<double>(i));
                    cv::putText(display_image, buf, cv::Point(20, txt_y),
                                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2,
                                cv::LINE_AA);
                    txt_y += 30;
                }

                cv::Mat rot_mat;
                cv::Rodrigues(rvec_ref, rot_mat);
                double sy    = std::sqrt(rot_mat.at<double>(0, 0) * rot_mat.at<double>(0, 0) +
                                         rot_mat.at<double>(1, 0) * rot_mat.at<double>(1, 0));
                double roll  = std::atan2(rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));
                double pitch = std::atan2(-rot_mat.at<double>(2, 0), sy);
                double yaw   = std::atan2(rot_mat.at<double>(1, 0), rot_mat.at<double>(0, 0));

                std::array<std::pair<std::string, double>, 3> r_labels = {
                    {{"roll", roll * 180.0 / CV_PI},
                     {"pitch", pitch * 180.0 / CV_PI},
                     {"yaw", yaw * 180.0 / CV_PI}}};
                for (const auto& [label, value] : r_labels) {
                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "%s: %.4f deg", label.c_str(), value);
                    cv::putText(display_image, buf, cv::Point(20, txt_y),
                                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2,
                                cv::LINE_AA);
                    txt_y += 30;
                }

                if (display_width_ > 0 && display_height_ > 0) {
                    cv::Mat display_resized;
                    cv::resize(display_image, display_resized, cv::Size(display_width_, display_height_));
                    cv::imshow("AprilTag Pose Estimator Result", display_resized);
                } else {
                    cv::imshow("AprilTag Pose Estimator Result", display_image);
                }
                cv::waitKey(1);
            } catch (const cv::Exception& e) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                     "Failed to show service result window: %s", e.what());
            }
        }
    }

    // 3. Reject when the group has no valid pose
    if (!latest_valid_per_group_[group]) {
        response->success = false;
        response->message = "No recent valid target poses for group '" + group + "'";
        RCLCPP_WARN(this->get_logger(),
                    "Service: no recent valid poses for group '%s'", group.c_str());
        return;
    }

    // 4. Reject if no detection newer than request_time
    if (latest_timestamp_ < request->request_time) {
        response->success = false;
        response->message = "No detection newer than request_time";
        return;
    }

    // 5. Fill response with the base marker pose
    const Eigen::Matrix4f& base_xf  = latest_base_transform_per_group_[group];
    response->data_time             = latest_timestamp_;
    response->poses.header.stamp    = latest_timestamp_;
    response->poses.header.frame_id = camera_frame_;
    response->poses.poses.push_back(matrixToPose(base_xf));
    response->success = true;
    response->message = "Target point pose retrieved successfully (group='" + group + "')";

    RCLCPP_INFO(this->get_logger(), "Service: returned base pose for group '%s'", group.c_str());
}

void PoseEstimatorNode::setMarkerGroupsServiceCallback(
    std::shared_ptr<apriltag_pose_estimator_msgs::srv::SetMarkerGroups::Request>  request,
    std::shared_ptr<apriltag_pose_estimator_msgs::srv::SetMarkerGroups::Response> response) {
    auto reject = [&](const std::string& reason) {
        response->success = false;
        response->message = reason;
        RCLCPP_WARN(this->get_logger(), "set_marker_groups rejected: %s", reason.c_str());
    };

    // 1. Validate request
    if (!std::isfinite(request->tag_size) || request->tag_size <= 0.0) {
        reject("tag_size must be finite and > 0 (got " + std::to_string(request->tag_size) + ")");
        return;
    }
    if (!AprilTagDetector::isSupportedFamily(request->tag_family)) {
        reject("unsupported tag_family '" + request->tag_family + "'");
        return;
    }
    std::vector<std::string>           names;
    std::map<std::string, GroupConfig> configs;
    for (const auto& group : request->groups) {
        names.push_back(group.name);
        configs[group.name] = GroupConfig{
            std::vector<int64_t>(group.marker_ids.begin(), group.marker_ids.end()),
            group.base_marker_id,
            group.marker_offsets};
    }
    const std::string error = validateGroups(names, configs);
    if (!error.empty()) {
        reject(error);
        return;
    }

    // 2. Build a detector when tag_family or tag_size changes
    std::unique_ptr<AprilTagDetector> detector;
    if (request->tag_family != tag_family_ || request->tag_size != tag_size_) {
        detector = std::make_unique<AprilTagDetector>(request->tag_family, request->tag_size);
    }

    // 3. Replace the definition
    {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        if (detector) {
            detector_ = std::move(detector);
        }
        tag_family_    = request->tag_family;
        tag_size_      = request->tag_size;
        group_names_   = std::move(names);
        group_configs_ = std::move(configs);
        resetGroupState();
    }

    // 4. Announce the definition
    publishGroupNamesLatched();
    logGroups();
    response->success = true;
    response->message = "Applied " + std::to_string(group_names_.size()) + " marker group(s)";
}

// ========================================================================
//  INTERNAL  -  called by the constructor and callbacks
// ========================================================================
// ----------------- Group definition -----------------
void PoseEstimatorNode::parseGroupsFromParams() {
    // 1. Read group order
    this->declare_parameter("group_names", std::vector<std::string>{});
    auto names = this->get_parameter("group_names").as_string_array();
    if (names.empty()) {
        RCLCPP_WARN(this->get_logger(), "No group_names in yaml; waiting for ~/set_marker_groups");
        return;
    }

    // 2. Read each group's parameters
    std::map<std::string, GroupConfig> configs;
    for (const auto& name : names) {
        const std::string prefix = "groups." + name + ".";
        if (this->has_parameter(prefix + "marker_ids")) {
            continue;  // Duplicate name, rejected by validateGroups
        }
        this->declare_parameter(prefix + "marker_ids", std::vector<int64_t>{});
        this->declare_parameter(prefix + "base_marker_id", -1);
        this->declare_parameter(prefix + "marker_offsets", std::vector<double>{});

        GroupConfig g;
        g.marker_ids     = this->get_parameter(prefix + "marker_ids").as_integer_array();
        g.base_marker_id = this->get_parameter(prefix + "base_marker_id").as_int();
        g.marker_offsets = this->get_parameter(prefix + "marker_offsets").as_double_array();
        configs[name]    = std::move(g);
    }

    // 3. Validate with the same rules as the service
    const std::string error = validateGroups(names, configs);
    if (!error.empty()) {
        RCLCPP_FATAL(this->get_logger(), "Invalid yaml groups: %s", error.c_str());
        rclcpp::shutdown();
        return;
    }
    group_names_   = names;
    group_configs_ = std::move(configs);
}

void PoseEstimatorNode::resetGroupState() {
    // 1. Drop state of previous groups
    estimators_.clear();
    latest_valid_per_group_.clear();
    latest_rvec_per_group_.clear();
    latest_tvec_per_group_.clear();
    latest_base_transform_per_group_.clear();

    // 2. Initialize state of current groups
    for (const auto& name : group_names_) {
        latest_valid_per_group_[name]          = false;
        latest_rvec_per_group_[name]           = cv::Mat::zeros(3, 1, CV_64F);
        latest_tvec_per_group_[name]           = cv::Mat::zeros(3, 1, CV_64F);
        latest_base_transform_per_group_[name] = Eigen::Matrix4f::Identity();
    }

    // 3. Create estimators once intrinsics are known
    if (camera_info_received_) {
        buildEstimators();
    }
}

void PoseEstimatorNode::buildEstimators() {
    // 1. Select distortion for PnP (false: rectified image)
    cv::Mat dist_for_pnp;
    if (use_distortion_from_camera_info_) {
        dist_for_pnp = dist_coeffs_;
    } else {
        dist_for_pnp = cv::Mat::zeros(5, 1, CV_64F);
    }

    // 2. Create one estimator per validated group
    estimators_.clear();
    for (const auto& name : group_names_) {
        const auto& g = group_configs_.at(name);

        std::vector<int> marker_ids_int;
        marker_ids_int.reserve(g.marker_ids.size());
        for (auto id : g.marker_ids) {
            marker_ids_int.push_back(static_cast<int>(id));
        }
        std::vector<float> marker_offsets_float;
        marker_offsets_float.reserve(g.marker_offsets.size());
        for (auto v : g.marker_offsets) {
            marker_offsets_float.push_back(static_cast<float>(v));
        }

        // [Zero base offset]
        const size_t base_index =
            std::find(g.marker_ids.begin(), g.marker_ids.end(), g.base_marker_id) - g.marker_ids.begin();
        for (size_t k = base_index * 6; k < base_index * 6 + 6; k++) {
            if (std::abs(marker_offsets_float[k]) > 1e-9) {
                RCLCPP_WARN(this->get_logger(),
                            "[%s] base_marker marker_offsets[%zu]=%.6f non-zero; forcing to 0",
                            name.c_str(), k, marker_offsets_float[k]);
                marker_offsets_float[k] = 0.0f;
            }
        }

        estimators_[name] = std::make_unique<MultiTagPoseEstimator>(
            marker_ids_int,
            marker_offsets_float,
            tag_size_,
            camera_matrix_,
            dist_for_pnp,
            static_cast<int>(g.base_marker_id));
    }
}

void PoseEstimatorNode::logGroups() {
    RCLCPP_INFO(this->get_logger(), "  Tag family: %s", tag_family_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Tag size: %.5f m", tag_size_);
    RCLCPP_INFO(this->get_logger(), "  Groups (%zu):", group_names_.size());
    for (const auto& name : group_names_) {
        const auto&        g = group_configs_.at(name);
        std::ostringstream ids_ss;
        for (size_t i = 0; i < g.marker_ids.size(); i++) {
            if (i)
                ids_ss << ", ";
            ids_ss << g.marker_ids[i];
        }
        RCLCPP_INFO(this->get_logger(), "    [%s] marker_ids=[%s] base=%ld",
                    name.c_str(), ids_ss.str().c_str(), g.base_marker_id);
    }
}

// ----------------- Publishing -----------------
void PoseEstimatorNode::publishGroupNamesLatched() {
    std_msgs::msg::String msg;
    std::ostringstream    ss;
    for (size_t i = 0; i < group_names_.size(); i++) {
        if (i)
            ss << ",";
        ss << group_names_[i];
    }
    msg.data = ss.str();
    group_names_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Published latched group_names: '%s'", msg.data.c_str());
}

void PoseEstimatorNode::publishTagDetection(const std::string& reference_group) {
    apriltag_pose_estimator_msgs::msg::TagDetection detection_msg;

    const bool  valid    = latest_valid_per_group_[reference_group];
    const auto& rvec_ref = latest_rvec_per_group_[reference_group];
    const auto& tvec_ref = latest_tvec_per_group_[reference_group];

    detection_msg.tag_detected = valid;
    detection_msg.tag_size     = tag_size_;

    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            detection_msg.camera_matrix[r * 3 + c] = camera_matrix_.at<double>(r, c);
        }
    }
    detection_msg.dist_coeffs.resize(dist_coeffs_.rows);
    for (int i = 0; i < dist_coeffs_.rows; i++) {
        detection_msg.dist_coeffs[i] = dist_coeffs_.at<double>(i, 0);
    }
    for (int i = 0; i < 3; i++) {
        detection_msg.rvec[i] = rvec_ref.at<double>(i);
        detection_msg.tvec[i] = tvec_ref.at<double>(i);
    }

    tag_detection_pub_->publish(detection_msg);
}

geometry_msgs::msg::Pose PoseEstimatorNode::matrixToPose(const Eigen::Matrix4f& matrix) {
    geometry_msgs::msg::Pose pose;
    pose.position.x             = matrix(0, 3);
    pose.position.y             = matrix(1, 3);
    pose.position.z             = matrix(2, 3);
    Eigen::Matrix3f    rotation = matrix.block<3, 3>(0, 0);
    Eigen::Quaternionf quat(rotation);
    pose.orientation.x = quat.x();
    pose.orientation.y = quat.y();
    pose.orientation.z = quat.z();
    pose.orientation.w = quat.w();
    return pose;
}

geometry_msgs::msg::Pose PoseEstimatorNode::makeNanPose() {
    geometry_msgs::msg::Pose p;
    const float              nan = std::numeric_limits<float>::quiet_NaN();
    p.position.x                 = nan;
    p.position.y                 = nan;
    p.position.z                 = nan;
    p.orientation.x              = nan;
    p.orientation.y              = nan;
    p.orientation.z              = nan;
    p.orientation.w              = nan;
    return p;
}

}  // namespace apriltag_pose_estimator
