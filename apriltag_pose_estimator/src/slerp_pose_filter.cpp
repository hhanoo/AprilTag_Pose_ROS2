#include "apriltag_pose_estimator/slerp_pose_filter.hpp"

#include <algorithm>
#include <cmath>

namespace apriltag_pose_estimator {

// ========================================================================
//  LIFECYCLE  -  called by MultiTagPoseEstimator
// ========================================================================
PoseFilter::PoseFilter(const PoseFilterConfig& config) : config_(config) {}

// ========================================================================
//  FILTERING  -  called by MultiTagPoseEstimator
// ========================================================================
Eigen::Matrix4f PoseFilter::filter(const Eigen::Matrix4f& rawPose) {
    Eigen::Quaternionf rawQ(rawPose.block<3, 3>(0, 0));
    Eigen::Vector3f    rawT = rawPose.block<3, 1>(0, 3);
    rawQ                    = normalizeQuaternion(rawQ);

    // 1. Return the first pose unfiltered
    if (!initialized_) {
        filteredRotation_    = rawQ;
        filteredTranslation_ = rawT;
        initialized_         = true;
        Eigen::Matrix4f r    = Eigen::Matrix4f::Identity();
        r.block<3, 3>(0, 0)  = rawQ.toRotationMatrix();
        r.block<3, 1>(0, 3)  = rawT;
        return r;
    }

    // 2. Flip rawQ so SLERP takes the short path
    if (filteredRotation_.dot(rawQ) < 0)
        rawQ.coeffs() = -rawQ.coeffs();

    // 3. Measure rotation (deg) and translation (mm) change
    auto  diffQ    = normalizeQuaternion(filteredRotation_.conjugate() * rawQ);
    float angleDeg = 2.0f * std::acos(std::min(1.0f, std::abs(diffQ.w()))) * 180.0f / M_PI;
    float transMm  = (rawT - filteredTranslation_).norm() * 1000.0f;

    // 4. Pick alpha from the change magnitude
    float rotAlpha   = computeAdaptiveAlpha(angleDeg, config_.stationaryThresholdDeg,
                                            config_.movingThresholdDeg);
    float transAlpha = computeAdaptiveAlpha(transMm, config_.stationaryThresholdMm,
                                            config_.movingThresholdMm);

    // 5. SLERP rotation and LERP translation
    filteredRotation_    = normalizeQuaternion(filteredRotation_.slerp(rotAlpha, rawQ));
    filteredTranslation_ = (1.0f - transAlpha) * filteredTranslation_ + transAlpha * rawT;

    Eigen::Matrix4f result   = Eigen::Matrix4f::Identity();
    result.block<3, 3>(0, 0) = filteredRotation_.toRotationMatrix();
    result.block<3, 1>(0, 3) = filteredTranslation_;
    return result;
}

void PoseFilter::reset() { initialized_ = false; }

// ========================================================================
//  INTERNAL  -  called by filter()
// ========================================================================
Eigen::Quaternionf PoseFilter::normalizeQuaternion(const Eigen::Quaternionf& q) const {
    auto n = q.normalized();
    // [Canonical sign]
    if (n.w() < 0)
        n.coeffs() = -n.coeffs();
    return n;
}

float PoseFilter::computeAdaptiveAlpha(float change, float stThresh, float mvThresh) const {
    if (change <= stThresh)
        return config_.minAlpha;
    if (change >= mvThresh)
        return config_.maxAlpha;
    float t = (change - stThresh) / (mvThresh - stThresh);
    return config_.minAlpha + t * (config_.maxAlpha - config_.minAlpha);
}

}  // namespace apriltag_pose_estimator
