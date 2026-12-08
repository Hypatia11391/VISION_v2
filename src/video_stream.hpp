#pragma once

#include <opencv2/opencv.hpp>
#include "utils.hpp"

namespace VS {
class VideoStream {
private:
    int camId;
    VS::ThreadSafeQueue<Image>& outputQueue;
    nt::NetworkTableInstance& ntInst;

public:
    VideoStream(int camId, VS::ThreadSafeQueue<Image>& outputQueue, nt::NetworkTableInstance& ntInst);

    double computeRealtimeMonotonicOffsetMs();
    void videoStream();

};
}