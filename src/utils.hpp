#pragma once

#include <string>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <format>
#include <networktables/NetworkTableInstance.h>

#include "Eigen/Dense"
#include <opencv2/opencv.hpp>

namespace  VS {

struct Points{
    int set_id;
    std::vector<cv::Point3d> obj_points;
    std::vector<cv::Point2d> img_points;
};

struct CameraInfo {
    int cam_res_width;
    int cam_res_height;    
    int cam_FPS;
    std::vector<double> distortion_constants;
    cv::Matx33d intrinsics;
    const std::string device_path;
};

struct Image {
    cv::Mat frame;
    int camera_id;
    double timestamp;
    uint64_t frame_sequence_number;
};

struct CameraPose {
    int apriltag_set_number;
    Eigen::Matrix4d pose;
    Eigen::Matrix<double, 6, 1> uncertainty;
};

struct CameraPoseSet {
    int camera_id;
    std::vector<CameraPose> camera_poses;
    double timestamp;
};

inline int64_t get_synced_time_ms(nt::NetworkTableInstance inst) {
    std::cout << std::format("{}, {}", nt::Now(), inst.GetServerTimeOffset().value_or(0)) << std::endl;
    double micro_s = static_cast<double>(nt::Now() + inst.GetServerTimeOffset().value_or(0));
    double ms = micro_s/1000;
    std::cout << ms << std::endl;

    return ms;
}

inline Eigen::MatrixXd jacobianPsuedoInverse(const Eigen::MatrixXd &J, double lambda = 0.001) { // <--------- This is AI generated. Use at your own risk.
    int rows = J.rows(); // <------------ syntax error: J is pointer?
    int cols = J.cols();
    
    if (rows <= cols) {
        // Fat or square matrix
        Eigen::MatrixXd JJt = J * J.transpose();
        Eigen::MatrixXd I = Eigen::MatrixXd::Identity(rows, rows);
        return J.transpose() * (JJt + lambda * lambda * I).inverse();
    } else {
        // Tall matrix
        Eigen::MatrixXd JtJ = J.transpose() * J;
        Eigen::MatrixXd I = Eigen::MatrixXd::Identity(cols, cols);
        return (JtJ + lambda * lambda * I).inverse() * J.transpose();
    }
}

inline Eigen::Matrix4d getTransform(const cv::Mat rvec, const cv::Mat tvec) {
    cv::Mat rotation_matrix;
    Eigen::Matrix4d T_out;// = Eigen::Matrix4d::Identity();// <------------- May need initialization.

    // Convert the rotation vector
    cv::Rodrigues(rvec, rotation_matrix);
    Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> eigen_rot((double*)rotation_matrix.data);
    T_out.block<3,3>(0,0) = eigen_rot;

    // Convert the translation vector
    T_out.block<3, 1>(0, 3) = Eigen::Vector3d::Map((double*)tvec.data);
    T_out.block<1,4>(3,0) = Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0);

    return T_out;
}

inline Eigen::Matrix<double, 6, 6> transformPoseCovariance(
    const Eigen::Matrix<double, 6, 6>& cov_in,
    const Eigen::Matrix4d& T_source_to_target) // Transformation matrix from source to target frame
    {
    Eigen::Matrix3d R_source_to_target = T_source_to_target.block<3, 3>(0,0);

    // Build the 6x6 Jacobian block matrix for a rigid body transformation
    // State layout: [translation (3), rotation/orientation (3)]
    Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Zero();
    
    // Top-left block: rotation affects the translated position
    J.block<3, 3>(0, 0) = R_source_to_target;
    
    // Top-right block: skew-symmetric matrix of translation affecting rotation part
    Eigen::Matrix3d t_skew;
    t_skew <<     0, -T_source_to_target(2, 3),  T_source_to_target(1, 3),
               T_source_to_target(2, 3),     0, -T_source_to_target(0, 3),
              -T_source_to_target(1, 3),  T_source_to_target(0, 3),     0;
              
    J.block<3, 3>(0, 3) = t_skew * R_source_to_target;
    
    // Bottom-right block: rotation affects the orientation covariance block
    J.block<3, 3>(3, 3) = R_source_to_target;

    // Error propagation: J * C_in * J^T
    Eigen::Matrix<double, 6, 6> cov_out = J * cov_in * J.transpose();
    return cov_out;
}


template <typename T>
class ThreadSafeQueue { // <---------------------------------- This function was AI generated. Seems to work however.
    private:
        std::queue<T> queue_;
        std::mutex mutex_;
        std::condition_variable cond_var_;
        size_t max_size_;

    public:
        // Set a small max_size to prevent the queue from growing infinitely if computation falls behind capture.
        ThreadSafeQueue(size_t max_size = 1) : max_size_(max_size) {}

        // Called by the producer thread
        void push(T item) {
            // std::lock_guard automatically locks the mutex, and unlocks it when this function finishes.
            std::lock_guard<std::mutex> lock(mutex_);
            
            // Drop the oldest frame if falling behind.
            if (queue_.size() >= max_size_) {
                queue_.pop(); 
            }
            
            queue_.push(std::move(item));
            
            // Wake up ONE sleeping consumer thread that is waiting on this queue.
            cond_var_.notify_one(); 
        }

        // Called by the consumer thread)
        void pop(T& item) {
            //std::cout << "Entering pop, empty = " << queue_.empty() << std::endl;

            // std::unique_lock is required for condition variables.
            std::unique_lock<std::mutex> lock(mutex_);

            //std::cout << "Created Lock" << std::endl;
            
            // This puts the thread to sleep until the queue is not empty. It safely releases the mutex while sleeping, and reacquires it upon waking.
            cond_var_.wait(lock, [this]() { return !queue_.empty(); });
            
	        //std::cout << "Waited" << std::endl;

            item = std::move(queue_.front());
            queue_.pop();

            //std::cout << "Popped" << std::endl;
            
            // The lock is automatically released when this function ends.
        }
    };
}
