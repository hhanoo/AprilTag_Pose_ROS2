#include "apriltag_pose_estimator/group_config.hpp"

#include <algorithm>
#include <set>

namespace apriltag_pose_estimator {

// ========================================================================
//  GROUP DEFINITION  -  called by PoseEstimatorNode
// ========================================================================
// ----------------- Parsing / validation -----------------
std::string validateGroups(
    const std::vector<std::string>&           names,
    const std::map<std::string, GroupConfig>& configs) {
    std::set<std::string> seen;
    for (const auto& name : names) {
        // [Name]
        if (name.empty()) {
            return "group name must not be empty";
        }
        if (!seen.insert(name).second) {
            return "duplicate group name '" + name + "'";
        }

        // [Config]
        const GroupConfig& g = configs.at(name);
        const size_t       N = g.marker_ids.size();
        if (N == 0) {
            return "group '" + name + "' has empty marker_ids";
        }
        if (std::set<int64_t>(g.marker_ids.begin(), g.marker_ids.end()).size() != N) {
            return "group '" + name + "' has duplicate marker_ids";
        }
        if (g.marker_offsets.size() != N * 6) {
            return "group '" + name + "' marker_offsets size " + std::to_string(g.marker_offsets.size()) +
                   " != 6 * " + std::to_string(N);
        }
        if (std::find(g.marker_ids.begin(), g.marker_ids.end(), g.base_marker_id) == g.marker_ids.end()) {
            return "group '" + name + "' base_marker_id " + std::to_string(g.base_marker_id) +
                   " not in its marker_ids";
        }
    }
    return "";
}

}  // namespace apriltag_pose_estimator
