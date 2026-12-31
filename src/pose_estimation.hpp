#pragma once

// Libraries
#include <apriltag/apriltag_pose.h>
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <apriltag/common/zarray.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <atomic>

#include "Eigen/Dense"

// Custom Headers
#include "utils.hpp"

namespace VS {
class PoseEstimator {
private:
    // Local variables
    int camId;
    VS::ThreadSafeQueue<Image>& frameQueue;
    VS::ThreadSafeQueue<CameraPoseSet>& outputPoseQueue;

    // Returns the object and imag points of the detections in the image, that are in the apritag set defined by Constants::APRILTAG_IDS_FOR_EACH_FRAME[setId].
    std::vector<VS::Points> getPoints(zarray_t *detections);

    // Finds the uncertainty of the estimated pose. Outputs the 6 DOF standard deviations.
    Eigen::Matrix<double, 6, 6> getCovMat(VS::Points actualPoints, cv::Mat inliers, Eigen::Matrix4d T_mat, cv::Mat rvec, cv::Mat tvec);// Extra function, compute covariance.

    // Takes in a points object, and outputs a pose transform and covariance matrix
    VS::CameraPoseSet estimatePose(std::vector<VS::Points> points);

public:
    void run(); // Creates the thread to process detections and runs private functions to produce poses. Writes poses to buffer

    PoseEstimator(int id, VS::ThreadSafeQueue<Image>& inputQueue, VS::ThreadSafeQueue<CameraPoseSet>& outputQueue);
    
    std::atomic<bool> running{false};
};
}
