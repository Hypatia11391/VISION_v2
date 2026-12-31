#include <opencv2/opencv.hpp>

#include <iostream>
#include <opencv2/videoio.hpp>
#include <vector>
#include <numeric>
#include "utils.hpp"

#include "constants.hpp"
#include "video_stream.hpp"

VS::VideoStream::VideoStream(int id, VS::ThreadSafeQueue<Image>& queue, nt::NetworkTableInstance& tableInst)
    : camId(id), outputQueue(queue), ntInst(tableInst) {}

void VS::VideoStream::videoStream() {
    // Initialize camera using the persistent V4L2 path
    cv::VideoCapture cap(Constants::CAMERAS[camId].devicePath, cv::CAP_V4L2);

    if (!cap.isOpened()) {
        std::cout << "Error: Could not open camera " << camId << " at " << Constants::CAMERAS[camId].devicePath << std::endl;
        return;
    }
    
    using Clk = std::chrono::steady_clock;
    auto ms = [](auto d){ return std::chrono::duration<double, std::milli>(d).count(); };

    // Calc time offset between monotomic and systemclock
    double t1 = VS::getSyncedTimeMs(ntInst);
    auto mono = Clk::now(); // Note: steady clock is the monotomic
    double t2 = VS::getSyncedTimeMs(ntInst);

    //std::cout << "t2 = " << t2 << std::endl;

    double monoMs = duration_cast<std::chrono::duration<double, std::milli>>(mono.time_since_epoch()).count();
    double tMidMs = (t1 + t2) / 2.0;
    //std::cout << tMidMs << std::endl;
    double offset = tMidMs - monoMs;

    // Hardware configurations.
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V')); // <------ try YUV2. That might be bad, or might work better.
    cap.set(cv::CAP_PROP_CONVERT_RGB, 0);
    cap.set(cv::CAP_PROP_FRAME_WIDTH, Constants::CAMERAS[camId].camResWidth);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, Constants::CAMERAS[camId].camResHeight);
    cap.set(cv::CAP_PROP_FPS, Constants::CAMERAS[camId].camFPS);

    cap.set(cv::CAP_PROP_AUTO_EXPOSURE, 1); 
    double exposureValue = Constants::EXPOSURE_TIME; 
    bool success = cap.set(cv::CAP_PROP_EXPOSURE, exposureValue);
    if (success) {
        std::cout << "Exposure successfully set to: " << exposureValue/10 << "ms" << std::endl;
        status.store(VS::VideoStreamStatus::Ok);
    } else {
        std::cerr << "Warning: Failed to set exposure. Property might not be supported by this camera/driver." << std::endl;
        status.store(VS::VideoStreamStatus::ExposureUnset);
    }

    int f = (int)cap.get(cv::CAP_PROP_FOURCC);
    std::cout << "fourcc: " << char(f & 255) << char((f >> 8) & 255 )
            << char((f >> 16) & 255) << char((f >> 24) & 255)
            << "  " << cap.get(cv::CAP_PROP_FRAME_WIDTH) << "x" << cap.get(cv::CAP_PROP_FRAME_HEIGHT)
            << "  fps " << cap.get(cv::CAP_PROP_FPS) << std::endl;


    uint64_t frameCount = 0;
    cv::Mat currentFrame;
    double captureTimeMonotomic;

    // Diagnostics
    uint64_t lastDiagnosticFrame = 0;
    double fpsMsCounterInit = duration_cast<std::chrono::duration<double, std::milli>>(Clk::now().time_since_epoch()).count();
    std::vector<double> frameAges;

    // Continuous capture loop
    while (true) {
        // FPS diagnostic
        double fpsMsCounterCurrent = duration_cast<std::chrono::duration<double, std::milli>>(Clk::now().time_since_epoch()).count();
        double msSinceLastSample = fpsMsCounterCurrent - fpsMsCounterInit;
        if (msSinceLastSample > 1000) {
            double fps = 1000*(frameCount - lastDiagnosticFrame)/msSinceLastSample;
            //std::cout << "Currently running at " << fps << "fps" << std::endl;

            //if (!frameAges.empty()) {
            //    double avgFrameAge = std::accumulate(frameAges.begin(), frameAges.end(), 0.0)/frameAges.size();
            //    std::cout << "Avg frame age: " << avgFrameAge << "ms\n";
            //}

            fpsMsCounterInit = fpsMsCounterCurrent;
            lastDiagnosticFrame = frameCount;
        }

        auto t0 = Clk::now();
        if (cap.grab()) {
            auto t1 = Clk::now();
            double grabMs = ms(t1.time_since_epoch()) - ms(t0.time_since_epoch());
            //std:: cout << "Grabbed frame in: " << grabMs << "ms\n";

            captureTimeMonotomic = cap.get(cv::CAP_PROP_POS_MSEC);
            double nowMonoMs = std::chrono::duration<double, std::milli>(Clk::now().time_since_epoch()).count();
            double ageMs = nowMonoMs - captureTimeMonotomic;  // log this
            frameAges.push_back(ageMs);
        }
        else {
            std::cerr << "Warning: Dropped frame number " << frameCount << " on camera " << camId << std::endl;
            frameCount++;
            framesDropped++;
            continue;
        }

        auto retT0 = Clk::now();
        if (cap.retrieve(currentFrame)) {
            auto retT1 = Clk::now();
            double retMs = ms(retT1.time_since_epoch()) - ms(retT0.time_since_epoch());
            //std:: cout << "Retrieved frame in: " << retMs << "ms\n";
            frameCount++;

            // Package frame data
            Image image;
            if (currentFrame.channels() == 2) {
                cv::extractChannel(currentFrame, image.frame, 0);   // new 1-channel Mat, no clone needed
            } else if (currentFrame.channels() == 1) {
                image.frame = currentFrame.clone();
            } else {
                cv::cvtColor(currentFrame, image.frame, cv::COLOR_BGR2GRAY);
            }

            // Package metadata
            image.cameraId = camId;
            image.timestamp = captureTimeMonotomic + offset;
	    //std::cout << "timestamp = " << image.timestamp << std::endl;
            image.frameSequenceNumber = frameCount;

            outputQueue.push(image);
        }

        auto t2 = Clk::now();
        double loopMs = ms(t2.time_since_epoch()) - ms(t0.time_since_epoch());
        //std::cout << "Loop ms: " << loopMs << std::endl;
    }
}
