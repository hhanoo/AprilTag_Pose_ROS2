#include <gtest/gtest.h>

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "apriltag_pose_estimator/april_tag_detector.hpp"
#include "apriltag_pose_estimator/group_config.hpp"

namespace apriltag_pose_estimator {

// ========================================================================
//  TEST CASES  -  called by gtest
// ========================================================================
// ----------------- Test data -----------------
struct Groups {
    // Two groups: a=[0,1,2] base 1, b=[10,11] base 11
    std::vector<std::string>           names_   = {"a", "b"};
    std::map<std::string, GroupConfig> configs_ = {
        {"a", {{0, 1, 2}, 1, std::vector<double>(18, 0.0)}},
        {"b", {{10, 11}, 11, std::vector<double>(12, 0.0)}},
    };

    std::string run() const { return validateGroups(names_, configs_); }
};

// ----------------- Valid input -----------------
TEST(ValidateGroupsTest, AcceptsValidGroups) { EXPECT_EQ(Groups{}.run(), ""); }

TEST(ValidateGroupsTest, AcceptsEmptyDefinition) { EXPECT_EQ(validateGroups({}, {}), ""); }

// ----------------- Rejected input -----------------
TEST(ValidateGroupsTest, RejectsInvalidGroups) {
    struct Case {
        const char*                  label;
        std::function<void(Groups&)> mutate;
    };
    const std::vector<Case> cases = {
        {"empty name", [](Groups& t) { t.names_ = {"a", ""}; t.configs_[""] = t.configs_["b"]; }},
        {"duplicate names", [](Groups& t) { t.names_ = {"a", "a"}; }},
        {"empty marker_ids", [](Groups& t) { t.configs_["b"].marker_ids.clear(); t.configs_["b"].marker_offsets.clear(); }},
        {"duplicate marker id", [](Groups& t) { t.configs_["a"].marker_ids = {0, 1, 1}; }},
        {"offsets not 6N", [](Groups& t) { t.configs_["a"].marker_offsets.pop_back(); }},
        {"base outside group", [](Groups& t) { t.configs_["a"].base_marker_id = 10; }},
    };
    for (const auto& c : cases) {
        Groups t;
        c.mutate(t);
        EXPECT_NE(t.run(), "") << c.label;
    }
}

// ----------------- Tag family -----------------
TEST(AprilTagDetectorFamilyTest, KnowsSupportedFamilies) {
    EXPECT_TRUE(AprilTagDetector::isSupportedFamily("tag36h11"));
    EXPECT_TRUE(AprilTagDetector::isSupportedFamily("tagStandard41h12"));
    EXPECT_FALSE(AprilTagDetector::isSupportedFamily("tag25h9"));
    EXPECT_FALSE(AprilTagDetector::isSupportedFamily(""));
}

}  // namespace apriltag_pose_estimator
