#pragma once

namespace recon {
namespace var {
    
constexpr int OUTPUT_WIDTH = 1024; 
constexpr int OUTPUT_HEIGHT = 1024; 

constexpr float REAL_RADIUS_VAL = 221.f;
constexpr float PIXEL_RADIUS = 512.f;
constexpr float PIXEL_RADIUS_2 = 262144.f;
constexpr float REAL_EDGE_SIZE = 70.f;
constexpr float REAL_SQUARE_SIZE = 225.f;

const cv::Scalar RED_LOWERB1 = {0, 50, 20};
const cv::Scalar RED_UPPERB1 = {10, 255, 255};

const cv::Scalar RED_LOWERB2 = {170, 50, 20};
const cv::Scalar RED_UPPERB2 = {179, 255, 255};

const cv::Scalar BLUE_LOWERB = {105, 50, 20};
const cv::Scalar BLUE_UPPERB  = {130, 255, 255};

const cv::Scalar YELLOW_LOWERB = {20, 120, 150};
const cv::Scalar YELLOW_UPPERB  = {30, 255, 255};

const cv::Scalar PURPLE_LOWERB = {135, 50, 20};
const cv::Scalar PURPLE_UPPERB  = {150, 255, 255};

const cv::Scalar GREEN_LOWERB = {50, 50, 20};
const cv::Scalar GREEN_UPPERB  = {70, 255, 255};

const cv::Scalar ORANGE_LOWERB = {10, 120, 150};
const cv::Scalar ORANGE_UPPERB = {20, 255, 255};

const cv::Scalar PINK_LOWERB = {160, 120, 150};
const cv::Scalar PINK_UPPERB = {180, 255, 255};

const cv::Scalar BROWN_LOWERB = {10, 120, 150};
const cv::Scalar BROWN_UPPERB = {20, 255, 100};

const cv::Scalar CYAN_LOWERB = {80, 120, 150};
const cv::Scalar CYAN_UPPERB = {90, 255, 255};

const cv::Scalar MAGENTA_LOWERB = {140, 120, 150};
const cv::Scalar MAGENTA_UPPERB = {160, 255, 255};


#define POW2(x) x*x

}; // namespace var
}; // namespace recon
