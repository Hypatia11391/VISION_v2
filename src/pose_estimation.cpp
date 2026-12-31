#include "Eigen/Dense"
#include <algorithm>

#include <apriltag/apriltag_pose.h>
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <apriltag/common/zarray.h>
#include <apriltag/common/zarray.h>

#include "pose_estimation.hpp"
#include "apriltag_locs.hpp"
#include "constants.hpp"
#include "utils.hpp"
#include <opencv2/core/eigen.hpp>
#include <vector>

VS::PoseEstimator::PoseEstimator(int id, VS::ThreadSafeQueue<Image>& inputQueue, VS::ThreadSafeQueue<CameraPoseSet>& outputQueue)
    : camId(id), frameQueue(inputQueue), outputPoseQueue(outputQueue) {}

std::vector<VS::Points> VS::PoseEstimator::getPoints(zarray_t *detections){ // <------------------------- Test point order. May be incorrect.
    std::array<Eigen::Vector4d, 4> objPointChoices;
    objPointChoices[0] = Eigen::Vector4d(-Constants::TAG_SIZE/2, Constants::TAG_SIZE/2, 0.0, 1.0);
    objPointChoices[1] = Eigen::Vector4d(Constants::TAG_SIZE/2, Constants::TAG_SIZE/2, 0.0, 1.0);
    objPointChoices[2] = Eigen::Vector4d(Constants::TAG_SIZE/2, -Constants::TAG_SIZE/2, 0.0, 1.0);
    objPointChoices[3] = Eigen::Vector4d(-Constants::TAG_SIZE/2, -Constants::TAG_SIZE/2, 0.0, 1.0);

    std::vector<VS::Points> out;

    for (int setId = 0; setId < Constants::NUM_REF_FRAMES; setId ++) {
        VS::Points points;
        points.setId = setId;

        // For each detection
        for (int i = 0; i < zarray_size(detections); i++) {
            apriltag_detection_t *det;
            zarray_get(detections, i, &det);

            // Check if the detection is in the set
            if (std::binary_search(Constants::APRILTAG_IDS_FOR_EACH_FRAME[setId].begin(), Constants::APRILTAG_IDS_FOR_EACH_FRAME[setId].end(), det->id)) {
                for (int corner = 0; corner < 4; corner ++) { // <----------------------------- Possible optimizations: Memory alocation of vector, and pose inversion to custom closed form function, or transpositiona rather than inversion.
                    Eigen::Vector4d objPointEigen = Constants::APRILTAG_POSES_IN_GLOBAL[det->id - 1]/*.inverse()*/ * objPointChoices[corner];
                    
                    cv::Point3d objPoint = {objPointEigen[0], objPointEigen[1], objPointEigen[2]};
                    cv::Point2d imPoint = {det->p[corner][0], det->p[corner][1]};

                    points.objPoints.push_back(objPoint);
                    points.imgPoints.push_back(imPoint);
                }
            }
        }

        out.push_back(points);
    }

    return out;
}

Eigen::Matrix<double, 6, 6> VS::PoseEstimator::getCovMat(VS::Points actualPoints, cv::Mat inliers, Eigen::Matrix4d T, cv::Mat rvec, cv::Mat tvec) {
    using Mat6 = Eigen::Matrix<double, 6, 6>;

    const Mat6 bad = Mat6::Identity() * 1e9; // <--------- Return this if not enough points fit or otherwise bad values
    const int N = inliers.rows;
    const int total = actualPoints.objPoints.size();
    if (N < 4) return bad;

    std::vector<cv::Point3d> objPts(N);
    std::vector<cv::Point2d> imgPts(N);
    for (int i = 0; i < N; i++) {
        int idx = inliers.at<int>(i, 0);
        objPts[i] = actualPoints.objPoints.at(idx);
        imgPts[i] = actualPoints.imgPoints.at(idx);
    }

    std::vector<cv::Point2d> reprojected;
    cv::Mat jacobian;
    cv::projectPoints(objPts, rvec, tvec,
                      Constants::CAMERAS[camId].intrinsics,
                      Constants::CAMERAS[camId].distortionConstants,
                      reprojected, jacobian);

    Eigen::VectorXd r(2 * N);
    for (int i = 0; i < N; i++) {
        r(2 * i)     = reprojected[i].x - imgPts[i].x;
        r(2 * i + 1) = reprojected[i].y - imgPts[i].y;
    }

    Eigen::MatrixXd J;
    cv::cv2eigen(jacobian.colRange(0, 6), J);

    Mat6 H = (J.transpose() * J) / Constants::PIXEL_SIGMA_SQ; // (JᵀJ) / σ² or the inverse of the cov matrix

    // Convert to cov mat in a numerically stable manner
    Eigen::LDLT<Mat6> ldlt(H);
    if (ldlt.info() != Eigen::Success || ldlt.rcond() < 1e-12) return bad;
    Mat6 cov = ldlt.solve(Mat6::Identity());

    // Scale based on other uncertainty measures.
    const double chi2 = r.squaredNorm() / Constants::PIXEL_SIGMA_SQ / (2.0 * N - 6.0);
    cov *= std::max(1.0, chi2);                                  // inflate only
    cov /= std::max(double(N) / total, 0.25);                    // rejected points => less trust
    
    cov = VS::transformPoseCovariance(cov, T*T); // <------------------------------------------------- Might be wrong, double check

    return cov;
}

VS::CameraPoseSet VS::PoseEstimator::estimatePose(std::vector<VS::Points> points) {
    VS::CameraPoseSet out;
    out.cameraId = camId;
    
    for (const auto& pointsInRefFrame : points) {
        if (pointsInRefFrame.objPoints.size() < 4) {
            continue;
        }

        VS::CameraPose pose;

        cv::Mat rvec;
        cv::Mat tvec;
        cv::Mat inliers;

        bool successfulPnP = cv::solvePnPRansac(pointsInRefFrame.objPoints,
                                                pointsInRefFrame.imgPoints,
                                                Constants::CAMERAS[camId].intrinsics,
                                                Constants::CAMERAS[camId].distortionConstants,
                                                rvec,
                                                tvec,
                                                false, // useExtrinsicGuess <------------ Coulb be true with an estimation of current pose as just the last frame. Try if needed for time optimization.
                                                Constants::ITERATIONS,
                                                Constants::REPROJECTION_ERROR,
                                                Constants::REQ_CONFIDENCE,
                                                inliers,
                                                cv::SOLVEPNP_ITERATIVE
        );

        if (!successfulPnP) {
            continue;
        }

        // Convert output Rodrigues and tvec to 4x4 transform matrix
        pose.pose = VS::getTransform(rvec, tvec).inverse();

        // Get pose standard deviations
        pose.uncertainty = getCovMat(pointsInRefFrame, inliers, pose.pose, rvec, tvec);

        pose.apriltagSetNumber = pointsInRefFrame.setId;

        out.cameraPoses.push_back(pose);
    }

    return out;

}

void VS::PoseEstimator::run() {
    VS::Image frame;
    //cv::Mat grayFrame;

    VS::CameraPoseSet currentPose;
    std::vector<VS::Points> points;

    apriltag_family_t *tf = tag36h11_create();
    apriltag_detector_t *td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);

    // Apriltag detector constants <------------------------------------- edit these?
    td->quad_decimate = Constants::QUAD_DECIMATE;
    td->quad_sigma = Constants::QUAD_SIGMA;
    td->nthreads = Constants::NTHREADS;
    td->refine_edges = Constants::REFINE_EDGES;
    
    running.store(true);
    struct Guard {
        std::atomic<bool>* runningAtomic;
        ~Guard() {
            runningAtomic->store(false);
        }
    } guard{.runningAtomic=&running};

    while (true) {
        frameQueue.pop(frame);

        auto currentTimeSys = std::chrono::system_clock::now();
        auto currentTime = currentTimeSys.time_since_epoch();
        double currentMs = std::chrono::duration_cast<std::chrono::milliseconds>(currentTime).count();

        const cv::Mat& grayFrame = frame.frame;

        image_u8_t im{
            .width = grayFrame.cols,
            .height = grayFrame.rows,
            .stride = (int)grayFrame.step, 
            .buf = grayFrame.data
        };

        auto start = std::chrono::high_resolution_clock::now();
        zarray_t *detections = apriltag_detector_detect(td, &im); // <------------- reference image?
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        
        if (zarray_size(detections) > 0) {
            points = getPoints(detections);
            currentPose = estimatePose(points);
            
            currentPose.timestamp = frame.timestamp;
            
//            std::cout << "Got image in: " << currentMs - currentPose.timestamp << " ms" << std::endl;
//            std::cout << "Got detections in: " << duration.count() << " ms\n";

            currentTimeSys = std::chrono::system_clock::now();
            currentTime = currentTimeSys.time_since_epoch();
            currentMs = std::chrono::duration_cast<std::chrono::milliseconds>(currentTime).count();
            std::cout << "Processing time: " << currentMs - currentPose.timestamp << " ms" << std::endl;
            if (!currentPose.cameraPoses.empty()) {
                std::cout << currentPose.cameraPoses[0].pose << "\n\n";
		std::cout << "Covariance:\n" << currentPose.cameraPoses[0].uncertainty << "\n\n";
//                std::cout << "Trying to push to pose queue: " << std::endl;
                outputPoseQueue.push(currentPose);
//                std::cout << "finished pushing" << std::endl;
            }
        }

        zarray_destroy(detections);
    };

    apriltag_detector_destroy(td);
    tag36h11_destroy(tf);
}
