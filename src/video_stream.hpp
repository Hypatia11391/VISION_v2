#pragma once

#include <atomic>
#include <opencv2/opencv.hpp>
#include "utils.hpp"

namespace VS {
enum class VideoStreamStatus {
    NotStarted,
    Ok,
    Broken,
    ExposureUnset,
};

class VideoStream {
private:
    int camId;
    VS::ThreadSafeQueue<Image>& outputQueue;
    nt::NetworkTableInstance& ntInst;

public:
    VideoStream(int camId, VS::ThreadSafeQueue<Image>& outputQueue, nt::NetworkTableInstance& ntInst);

    double computeRealtimeMonotonicOffsetMs();
    void videoStream();
    
    std::atomic<VS::VideoStreamStatus> status{VS::VideoStreamStatus::NotStarted};
    std::atomic<int> framesDropped{0};

};
}
