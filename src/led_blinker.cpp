#include <atomic>
#include <chrono>
#include <thread>

#include <gpiod.hpp>

#include "constants.hpp"
#include "video_stream.hpp"
#include "led_blinker.hpp"

using namespace std::chrono_literals;

void VS::blinkLEDs(
    std::stop_token stoken,
    std::vector<std::atomic<bool>*> poseEstimatorRunnings,
    std::vector<VideoStreamLEDInfo> videoStreamInfos,
    std::atomic<bool>* isNetworkConnected
) {
    auto request = gpiod::chip(Constants::GPIO_CHIP_NAME)
        .prepare_request()
        .set_consumer("VisionSystem")
        .add_line_settings(
            Constants::LED1_PIN,
            gpiod::line_settings()
                .set_direction(gpiod::line::direction::OUTPUT)
                .set_output_value(gpiod::line::value::INACTIVE)
        )
        .add_line_settings(
            Constants::LED2_PIN,
            gpiod::line_settings()
                .set_direction(gpiod::line::direction::OUTPUT)
                .set_output_value(gpiod::line::value::INACTIVE)
        )
        .add_line_settings(
            Constants::LED3_PIN,
            gpiod::line_settings()
                .set_direction(gpiod::line::direction::OUTPUT)
                .set_output_value(gpiod::line::value::INACTIVE)
        )
        .do_request();
    
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    VS::LEDState poseEstimatorLED {};
    VS::LEDState videoStreamLED {};
    VS::LEDState networkConnectionLED {};
    
    while (!stoken.stop_requested()) {
        now = std::chrono::steady_clock::now();
        
        // 1. pose estimator running LED
        
        if (now >= poseEstimatorLED.nextSetTime) {
            request.set_value(Constants::LED1_PIN, poseEstimatorLED.on ? gpiod::line::value::ACTIVE : gpiod::line::value::INACTIVE);
            
            int numRunning {};
            for (std::atomic<bool>* running : poseEstimatorRunnings) {
                if (running->load()) {
                    numRunning++;
                }
            }
            
            if (numRunning==0) {
                poseEstimatorLED.on = false;
                videoStreamLED.nextSetTime = now + 200ms;
            }
            else if (numRunning==poseEstimatorRunnings.size()) {
                poseEstimatorLED.on = true;
                poseEstimatorLED.nextSetTime = now + 200ms;
            }
            else {
                poseEstimatorLED.on = !poseEstimatorLED.on;
                poseEstimatorLED.nextSetTime = now + 350ms;
            }
        }
        
        // 2. video stream LED
        
        if (now >= videoStreamLED.nextSetTime) {
            request.set_value(Constants::LED2_PIN, videoStreamLED.on ? gpiod::line::value::ACTIVE : gpiod::line::value::INACTIVE);
            
            if (now < videoStreamLED.sequenceEndTime) {
                videoStreamLED.on = !videoStreamLED.on;
                videoStreamLED.nextSetTime = now + videoStreamLED.sequenceInterval;
            }
            
            else {
                int numOk {};
                bool anyExposureUnset = false;
                bool frameDropped = false;
                for (VS::VideoStreamLEDInfo info : videoStreamInfos) {
                    if (info.framesDropped->load() > info.prevFramesDropped) {
                        frameDropped = true;
                        info.prevFramesDropped = info.framesDropped->load();
                        continue;
                    }
                    
                    switch (info.status->load()) {
                        case VS::VideoStreamStatus::ExposureUnset:
                            anyExposureUnset = true;  // intentionally no break so exposureunset counts as ok
                        case VS::VideoStreamStatus::Ok:
                            numOk++;
                            break;
                    }
                }
                
                if (numOk==0) {
                    videoStreamLED.on = false;
                    videoStreamLED.nextSetTime = now + 200ms;
                }
                else if (numOk==videoStreamInfos.size()) {
                    if (frameDropped) {
                        videoStreamLED.on = !videoStreamLED.on;
                        videoStreamLED.sequenceEndTime = now + 600ms;
                        videoStreamLED.sequenceInterval = 50ms;
                        videoStreamLED.nextSetTime = now + videoStreamLED.sequenceInterval;
                    }
                    else if (anyExposureUnset) {
                        videoStreamLED.on = !videoStreamLED.on;
                        videoStreamLED.nextSetTime = now + (videoStreamLED.on ? 230ms : 20ms);
                    }
                    else {
                        videoStreamLED.on = true;
                        videoStreamLED.nextSetTime = now + 200ms;
                    }
                }
                else {
                    videoStreamLED.on = !videoStreamLED.on;
                    videoStreamLED.nextSetTime = now + 350ms;
                }
            }
        }

        // 3. network connection LED
        
        if (now >= networkConnectionLED.nextSetTime) {
            request.set_value(Constants::LED2_PIN, videoStreamLED.on ? gpiod::line::value::ACTIVE : gpiod::line::value::INACTIVE); 
            
            networkConnectionLED.on = isNetworkConnected->load();
            networkConnectionLED.nextSetTime = now + 200ms;
        }
    }
    
    request.set_value(Constants::LED2_PIN, gpiod::line::value::INACTIVE);
}
