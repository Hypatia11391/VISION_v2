#include <atomic>

#include "network.hpp"
#include "constants.hpp"
#include "utils.hpp"
#include <vector>
//#include <chrono>
//#include <thread>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/DoubleTopic.h>
#include <networktables/DoubleArrayTopic.h>

VS::Network::Network(VS::ThreadSafeQueue<VS::CameraPoseSet>* inputQueue, nt::NetworkTableInstance& tableInst) : poseQueue(inputQueue), ntInst(tableInst) {}

void VS::Network::run() {
    VS::CameraPoseSet poses;

    auto table = ntInst.GetTable("datatable");
    auto posePub = table->GetDoubleArrayTopic("robot_pose").Publish({.periodic = Constants::NET_TABLE_UPDATE_SPEED/1000});

    while (true) {
        bool con = ntInst.IsConnected();
        isConnected.store(con);
        std::cout << "network connected:" << con << std::endl;
        
        //std::cout << "Trying to pop pose" << std::endl;
        poseQueue->pop(poses);
        //std::cout << "Succeeded popping pose" << std::endl;

        for (int j = 0; j < poses.cameraPoses.size(); j++) {
                // Serialize CameraPose struct into an array of doubles
                std::vector<double> poseVector;

                poseVector.push_back(poses.timestamp);
                poseVector.push_back(static_cast<double>(poses.cameraId));
                
                VS::CameraPose cameraPose = poses.cameraPoses[j];
                poseVector.push_back(static_cast<double>(cameraPose.apriltagSetNumber));
                poseVector.insert(poseVector.end(), cameraPose.pose.data(), cameraPose.pose.data() + cameraPose.pose.size());
                poseVector.insert(poseVector.end(), cameraPose.uncertainty.data(), cameraPose.uncertainty.data() + cameraPose.uncertainty.size());

                //std::cout << "Vals:" << std::endl;

                //for (const auto& val : poseVector) {
                //        std::cout << val << ", ";
                //}
                //std::cout << std::endl;

                posePub.Set(poseVector);
                //std::cout << "Set to network" << std::endl;
        }
    }
}
