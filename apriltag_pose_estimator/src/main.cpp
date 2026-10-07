#include <rclcpp/rclcpp.hpp>

#include "apriltag_pose_estimator/pose_estimator_node.hpp"

// ========================================================================
//  ENTRY POINT  -  called by ros2 run
// ========================================================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    // 1. Create the node (bad yaml overrides throw here)
    std::shared_ptr<apriltag_pose_estimator::PoseEstimatorNode> node;
    try {
        node = std::make_shared<apriltag_pose_estimator::PoseEstimatorNode>();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("pose_estimator_node"), "Startup failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    // 2. Constructor shuts down on invalid yaml groups
    if (!rclcpp::ok()) {
        return 1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
