#ifndef APRILTAG_POSE_ESTIMATOR__GROUP_CONFIG_HPP_
#define APRILTAG_POSE_ESTIMATOR__GROUP_CONFIG_HPP_

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace apriltag_pose_estimator {

// ========================================================================
//  GROUP DEFINITION  -  called by PoseEstimatorNode
// ========================================================================
// ----------------- Types -----------------
struct GroupConfig {
    std::vector<int64_t> marker_ids;      // Marker IDs
    int64_t              base_marker_id;  // Base marker ID
    std::vector<double>  marker_offsets;  // 6N flat (T_base <- marker_i)
};

// ----------------- Parsing / validation -----------------
// Returns "" when valid, else a one-line reason
std::string validateGroups(
    const std::vector<std::string>&           names,   // Group order
    const std::map<std::string, GroupConfig>& configs  // Config per group name
);

}  // namespace apriltag_pose_estimator

#endif  // APRILTAG_POSE_ESTIMATOR__GROUP_CONFIG_HPP_
