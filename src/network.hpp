#pragma once

#include <atomic>

#include "utils.hpp"
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

namespace VS {
class Network {
private:
    VS::ThreadSafeQueue<CameraPoseSet>* poseQueue;
    nt::NetworkTableInstance& ntInst;
public:
    Network(VS::ThreadSafeQueue<CameraPoseSet>* poseQueue, nt::NetworkTableInstance& ntInst);

    void run();
    
    std::atomic<bool> isConnected{false};
};
}
