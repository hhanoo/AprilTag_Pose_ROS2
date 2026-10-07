#include "apriltag_pose_estimator/april_tag_detector.hpp"

#include <iostream>

namespace apriltag_pose_estimator {

// ========================================================================
//  LIFECYCLE  -  called by PoseEstimatorNode
// ========================================================================
AprilTagDetector::AprilTagDetector(const std::string& tag_family, float tag_size)
    : tag_family_(tag_family), tag_size_(tag_size) {
    // 1. Create detector
    td_ = apriltag_detector_create();

    // 2. Create tag family (unknown falls back to tag36h11)
    if (tag_family == "tag36h11") {
        tf_ = tag36h11_create();
    } else if (tag_family == "tagStandard41h12") {
        tf_ = tagStandard41h12_create();
    } else {
        std::cerr << "Unknown tag family: " << tag_family << ", using tag36h11" << std::endl;
        tf_         = tag36h11_create();
        tag_family_ = "tag36h11";  // Lets the destructor free tf_
    }

    apriltag_detector_add_family(td_, tf_);

    // 3. Configure detector
    td_->quad_decimate = 2.0;
    td_->quad_sigma    = 0.0;
    td_->nthreads      = 4;
    td_->debug         = 0;
    td_->refine_edges  = 1;
}

AprilTagDetector::~AprilTagDetector() {
    if (td_) {
        apriltag_detector_destroy(td_);
    }

    if (tf_) {
        if (tag_family_ == "tag36h11") {
            tag36h11_destroy(tf_);
        } else if (tag_family_ == "tagStandard41h12") {
            tagStandard41h12_destroy(tf_);
        }
    }
}

// ========================================================================
//  DETECTION  -  called by PoseEstimatorNode
// ========================================================================
std::vector<TagDetection> AprilTagDetector::detect(
    const cv::Mat& image,
    const cv::Mat& camera_matrix,
    const cv::Mat& dist_coeffs) {
    std::vector<TagDetection> detections;

    // 1. Convert to grayscale
    cv::Mat gray;
    if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = image.clone();
    }

    // 2. Wrap as image_u8_t for the apriltag library
    image_u8_t im = {
        gray.cols,  // width
        gray.rows,  // height
        gray.cols,  // stride
        gray.data   // buf
    };

    // 3. Detect tags
    zarray_t* detections_zarray = apriltag_detector_detect(td_, &im);

    // 4. Build one TagDetection per detection
    for (int i = 0; i < zarray_size(detections_zarray); i++) {
        apriltag_detection_t* det;
        zarray_get(detections_zarray, i, &det);

        // [Corners]
        std::vector<cv::Point2f> corners;
        for (int j = 0; j < 4; j++) {
            corners.push_back(cv::Point2f(det->p[j][0], det->p[j][1]));
        }

        // [Tag pose]
        std::vector<cv::Point3f> object_points;
        float                    half_size = tag_size_ / 2.0f;
        object_points.push_back(cv::Point3f(-half_size, half_size, 0));
        object_points.push_back(cv::Point3f(half_size, half_size, 0));
        object_points.push_back(cv::Point3f(half_size, -half_size, 0));
        object_points.push_back(cv::Point3f(-half_size, -half_size, 0));

        cv::Mat rvec, tvec;
        cv::solvePnP(object_points, corners, camera_matrix, dist_coeffs, rvec, tvec);

        // [Pose matrix]
        cv::Mat rotation_matrix;
        cv::Rodrigues(rvec, rotation_matrix);

        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                pose(row, col) = rotation_matrix.at<double>(row, col);
            }
            pose(row, 3) = tvec.at<double>(row, 0);
        }

        // [Append]
        TagDetection detection;
        detection.id      = det->id;
        detection.pose    = pose;
        detection.corners = corners;

        detections.push_back(detection);
    }

    // 5. Free apriltag detections
    apriltag_detections_destroy(detections_zarray);

    return detections;
}

bool AprilTagDetector::isSupportedFamily(const std::string& tag_family) {
    return tag_family == "tag36h11" || tag_family == "tagStandard41h12";
}

}  // namespace apriltag_pose_estimator
