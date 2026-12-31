#pragma once

#include <vector>
#include <array>
#include <string_view>
#ifndef TURN_OFF_LEDS
#include <opencv2/opencv.hpp>
#include "utils.hpp"
#endif

namespace Constants {
#ifndef TURN_OFF_LEDS
    inline constexpr double TAG_SIZE = 0.1651; // Tag side length in meters
    inline constexpr double EXPOSURE_TIME = 20.0; // in 100s of microseconds (or .1 ms)
    
    // This is the number of reference frames to calculate the pose in.
    // Typically 1 global, + 1 for every important indipendant gamepice.
    // Eg. 3 for REBUILT 2026 (global, +1 for each hub).
    inline constexpr int NUM_REF_FRAMES = 3;

    // These are the sets of tag ids relevant for each reference frame. THEY MUST BE IN SORTED INCREASING ORDER!!!!
    inline const std::array<std::vector<int>, NUM_REF_FRAMES> APRILTAG_IDS_FOR_EACH_FRAME = {{
        {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32},
        {2, 3, 4, 5, 8, 9, 10, 11},
        {18, 19, 20, 21, 24, 25, 26, 27}
    }};

    inline const std::vector<VS::CameraInfo> CAMERAS = {
        // --- CAMERA 1 --- This is the camera with the black lens clamp
        {
            1600, 1304, 60, // int cam_res_width, int cam_res_height, int cam_FPS
            {-0.01998613, 0.01144283, -0.00374616, -0.00283593, -0.02289775}, // std::vector<double> distortion_constants
            cv::Matx33d(1373.92138, 0.0        ,   775.841832,// cv::Matx33d intrinsics <------------------------ PLACEHOLDERS
                                    0.0         , 1378.46488,  644.592015,
                                    0.0         , 0.0        , 1.0          ),
            "/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:1:1.0-video-index0"
        },
        
        // --- CAMERA 2 --- This is the camera with the purple lens clamp
        {
            1600, 1304, 60, // int cam_res_width, int cam_res_height, int cam_FPS
            {-0.04425403, 0.25513404, 0.0129561, -0.00213634, -0.35521685}, // std::vector<double> distortion_constants
            cv::Matx33d(1429.93305, 0.0        , 766.506697,// cv::Matx33d intrinsics <------------------------ PLACEHOLDERS
                        0.0       , 1441.82627 , 693.603607,
                        0.0       , 0.0        , 1.0          ),
            "/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0"
        }
    };

    inline constexpr double QUAD_DECIMATE = 3.0;
    inline constexpr double QUAD_SIGMA = 0.0;
    inline constexpr int NTHREADS = 1;
    inline constexpr int REFINE_EDGES = 1;
    
    inline constexpr int ITERATIONS = 100; // Number of iterations for the PnP algorithm to run
    inline constexpr double REPROJECTION_ERROR = 8.0;// reprojectionError (threshold to consider a point an inlier)
    inline constexpr double REQ_CONFIDENCE = 0.99; // Required confidence for the pnp algorithm. Increasing requires more iterations.

    inline constexpr double PIXEL_SIGMA_SQ = 1.0; // The estimated squared standard deviation in image point [pixels] accuracy

    inline constexpr double NET_TABLE_UPDATE_SPEED = 10; // ms
#endif
    
    // LED blinking
    inline constexpr std::string_view GPIO_CHIP_NAME = "/dev/gpiochip0";
    inline constexpr int LED1_PIN = 23;
    inline constexpr int LED2_PIN = 25;
    inline constexpr int LED3_PIN = 1;
}
