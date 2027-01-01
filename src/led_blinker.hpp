#pragma once

#include <atomic>
#include <chrono>
#include <thread>

#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

#include "video_stream.hpp"

namespace VS {
struct LEDState {
    LEDState() {
        std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
        nextSetTime = now;
        sequenceEndTime = now - std::chrono::milliseconds(1000);
    }
    
    std::chrono::steady_clock::time_point nextSetTime;
    bool on = false;
    std::chrono::steady_clock::time_point sequenceEndTime;
    std::chrono::milliseconds sequenceInterval = {};
};

struct VideoStreamLEDInfo {
    std::atomic<VS::VideoStreamStatus>* status;
    std::atomic<int>* framesDropped;
    int prevFramesDropped = 0;
};

void blinkLEDs(
    std::stop_token stoken,
    std::vector<std::atomic<bool>*> poseEstimatorRunnings,
    std::vector<VideoStreamLEDInfo> videoStreamInfos,
    nt::NetworkTableInstance& ntInst
);
}
