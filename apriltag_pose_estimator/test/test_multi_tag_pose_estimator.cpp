#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <vector>

#include "apriltag_pose_estimator/multi_tag_pose_estimator.hpp"
#include "apriltag_pose_estimator/tag_config.hpp"

namespace apriltag_pose_estimator {

// ========================================================================
//  TEST FIXTURE  -  used by the TEST_F cases
// ========================================================================
// Virtual camera, base marker 0, marker 1 at +x 0.2 m
class MultiTagPoseEstimatorTest : public ::testing::Test {
   protected:
    // ----------------- Setup -----------------
    // Fresh estimator per test isolates filter state
    void SetUp() override {
        // 1. Camera intrinsics (640x480, no distortion)
        camera_matrix_                  = cv::Mat::eye(3, 3, CV_64F);
        camera_matrix_.at<double>(0, 0) = 600.0;  // fx
        camera_matrix_.at<double>(1, 1) = 600.0;  // fy
        camera_matrix_.at<double>(0, 2) = 320.0;  // cx
        camera_matrix_.at<double>(1, 2) = 240.0;  // cy
        dist_coeffs_                    = cv::Mat::zeros(5, 1, CV_64F);

        // 2. Group: marker 0 is base, marker 1 at +x 0.2 m
        marker_ids_     = {0, 1};
        marker_offsets_ = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                           0.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

        estimator_ = std::make_unique<MultiTagPoseEstimator>(
            marker_ids_, marker_offsets_, tag_size_, camera_matrix_, dist_coeffs_);
    }

    // ----------------- Detection synthesis -----------------
    // Projects corners placed at marker_x_offsets
    std::vector<TagDetection> makeDetections(
        const cv::Mat& rvec, const cv::Mat& tvec,
        const std::vector<float>& marker_x_offsets) {
        const float a = tag_size_ / 2.0f;
        // [Estimator corner order]
        const std::vector<cv::Point3f> local_corners = {
            {-a, +a, 0.0f}, {+a, +a, 0.0f}, {+a, -a, 0.0f}, {-a, -a, 0.0f}};

        std::vector<TagDetection> detections;
        for (size_t i = 0; i < marker_ids_.size(); i++) {
            std::vector<cv::Point3f> pts3d;
            for (const auto& c : local_corners) {
                pts3d.emplace_back(c.x + marker_x_offsets[i], c.y, c.z);
            }
            std::vector<cv::Point2f> pts2d;
            cv::projectPoints(pts3d, rvec, tvec, camera_matrix_, dist_coeffs_, pts2d);

            TagDetection det;
            det.id      = marker_ids_[i];
            det.pose    = Eigen::Matrix4f::Identity();
            det.corners = pts2d;
            detections.push_back(det);
        }
        return detections;
    }

    // Frame matching the configured 0.2 m offset
    std::vector<TagDetection> validDetections(const cv::Mat& rvec, const cv::Mat& tvec) {
        return makeDetections(rvec, tvec, {0.0f, 0.2f});
    }

    // Marker 1 shifted +0.15 m: reprojection error > 15 px
    std::vector<TagDetection> outlierDetections(const cv::Mat& rvec, const cv::Mat& tvec) {
        return makeDetections(rvec, tvec, {0.0f, 0.35f});
    }

    // ----------------- Helpers -----------------
    // estimate() without the unused rvec/tvec outputs
    bool runEstimate(const std::vector<TagDetection>& dets, cv::Mat& img,
                     Eigen::Matrix4f& base_xf) {
        cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
        cv::Mat tvec = cv::Mat::zeros(3, 1, CV_64F);
        return estimator_->estimate(dets, img, rvec, tvec, base_xf);
    }

    // Black frame standing in for the node's vis_image
    cv::Mat blankImage() { return cv::Mat::zeros(480, 640, CV_8UC3); }

    // True when every pixel is still zero
    static bool imageUntouched(const cv::Mat& img) {
        cv::Scalar s = cv::sum(img);
        return (s[0] + s[1] + s[2] + s[3]) == 0.0;
    }

    // ----------------- Members: fixture data -----------------
    std::vector<int>                       marker_ids_;
    std::vector<float>                     marker_offsets_;
    float                                  tag_size_ = 0.1f;
    cv::Mat                                camera_matrix_;
    cv::Mat                                dist_coeffs_;
    std::unique_ptr<MultiTagPoseEstimator> estimator_;
};

// ========================================================================
//  TEST CASES  -  called by gtest
// ========================================================================
// ----------------- Outlier reuse limit -----------------
TEST_F(MultiTagPoseEstimatorTest, OutlierPoseReuseIsBounded) {
    cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 0.5);

    Eigen::Matrix4f base_xf;
    cv::Mat         img = blankImage();

    // 1. Valid frame stores a pose
    ASSERT_TRUE(runEstimate(validDetections(rvec, tvec), img, base_xf));

    // 2. Up to 5 outliers reuse the last pose
    for (int k = 0; k < 5; k++) {
        img = blankImage();
        EXPECT_TRUE(runEstimate(outlierDetections(rvec, tvec), img, base_xf))
            << "reuse frame " << k + 1 << " should still succeed";
    }

    // 3. The 6th consecutive outlier fails
    img = blankImage();
    EXPECT_FALSE(runEstimate(outlierDetections(rvec, tvec), img, base_xf))
        << "stale pose must not be reused beyond the reuse limit";

    // 4. A valid frame recovers
    img = blankImage();
    EXPECT_TRUE(runEstimate(validDetections(rvec, tvec), img, base_xf));
}

// ----------------- No axes for reused pose -----------------
TEST_F(MultiTagPoseEstimatorTest, NoAxesDrawnForReusedPose) {
    cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 0.5);

    Eigen::Matrix4f base_xf;

    // 1. Measured pose draws axes
    cv::Mat img_valid = blankImage();
    ASSERT_TRUE(runEstimate(validDetections(rvec, tvec), img_valid, base_xf));
    EXPECT_FALSE(imageUntouched(img_valid)) << "axes should be drawn for a measured pose";

    // 2. Reused pose draws nothing
    cv::Mat img_reuse = blankImage();
    ASSERT_TRUE(runEstimate(outlierDetections(rvec, tvec), img_reuse, base_xf));
    EXPECT_TRUE(imageUntouched(img_reuse))
        << "stale (reused) pose must not be visualized on the latest image";
}

// ----------------- Filter reset after detection gap -----------------
TEST_F(MultiTagPoseEstimatorTest, FilterResetsAfterDetectionGap) {
    cv::Mat rvec  = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat tvec1 = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 0.5);
    cv::Mat tvec2 = (cv::Mat_<double>(3, 1) << 0.3, 0.0, 0.5);  // Moved +x 0.3 m

    Eigen::Matrix4f base_xf;
    cv::Mat         img = blankImage();

    // 1. Estimate at P1 initializes the filter
    ASSERT_TRUE(runEstimate(validDetections(rvec, tvec1), img, base_xf));

    // 2. Five misses with marker 1 absent
    for (int k = 0; k < 5; k++) {
        auto only_base = validDetections(rvec, tvec1);
        only_base.resize(1);  // Keep marker 0 only
        img = blankImage();
        ASSERT_FALSE(runEstimate(only_base, img, base_xf));
    }

    // 3. P2 output is not blended with P1
    img = blankImage();
    ASSERT_TRUE(runEstimate(validDetections(rvec, tvec2), img, base_xf));
    EXPECT_NEAR(base_xf(0, 3), 0.3f, 1e-3f)
        << "pose after detection gap must not be blended with the stale filter state";
}

}  // namespace apriltag_pose_estimator
