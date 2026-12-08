#include <thread>
#include <iostream>
#include "network.hpp"
#include "utils.hpp"
#include "video_stream.hpp"
#include "pose_estimation.hpp"

int main () {
    // Create networking table.
    auto ntInst = nt::NetworkTableInstance::GetDefault();
    ntInst.StartClient4("RaspberryPiVision");
    ntInst.SetServerTeam(11391);
    ntInst.SetServer("10.113.91.2", 5810);

    // Set up queues for camera 0
    VS::ThreadSafeQueue<VS::Image> imageQueue0;
    VS::ThreadSafeQueue<VS::CameraPoseSet> outputPoseQueue;

    // Set up video streaming and pose estimator classes for camera 0
    VS::VideoStream stream0{0, imageQueue0, ntInst}; // <------------------------- ToDo, check device path
    VS::PoseEstimator estimator0{0, imageQueue0, outputPoseQueue};

    // Start stream and pose estimnaton threads for camera 0
    std::cout << "[INFO] Starting video stream 0 thread" << std::endl;
    std::thread tStream0(&VS::VideoStream::videoStream, &stream0);
    std::cout << "[INFO] Starting pose estimator 0 thread" << std::endl;
    std::thread tEstimator0(&VS::PoseEstimator::run, &estimator0);

    // Set up queues for camera 1
    VS::ThreadSafeQueue<VS::Image> imageQueue1;
    //VS::ThreadSafeQueue<VS::CameraPoseSet> poseQueue1;

    // Set up video streaming and pose estimator classes for camera 1
    VS::VideoStream stream1{1, imageQueue1, ntInst}; // <------------------------- ToDo, check device path
    VS::PoseEstimator estimator1{1, imageQueue1, outputPoseQueue};

    // Start stream and pose estimnaton threads for camera 1
    std::cout << "[INFO] Starting video stream 1 thread" << std::endl;
    std::thread tStream1(&VS::VideoStream::videoStream, &stream1);
    std::cout << "[INFO] Starting pose estimator 1 thread" << std::endl;
    std::thread tEstimator1(&VS::PoseEstimator::run, &estimator1);
    
    VS::Network networkObj(&outputPoseQueue, ntInst);
    std::cout << "[INFO] Starting networking thread" << std::endl;
    std::thread tNetwork(&VS::Network::run, &networkObj);

    // Make sure to wait for threads to finish
    tStream0.join();
    tEstimator0.join();
    tStream1.join();
    tEstimator1.join();
    tNetwork.join();

    return 0;
}