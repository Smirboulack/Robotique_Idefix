#include <cmath>

#include "utils.hpp"

using namespace recon;

#define REAL_RADIUS_VAL 221.f;  
#define REAL_EDGE_SIZE 70.f;  
// #define SETUP_MODE;

int iLowH = 0;
int iHighH = 179;

int iLowS = 200; 
int iHighS = 255;

int iLowV = 105;
int iHighV = 255;

int main(int argc, char** argv) 
{
    const char* capture = "../captures/combined-0001.mkv";
 
    cv::VideoCapture cap(capture); //capture the video from web cam
    if (!cap.isOpened())  // if not success, exit program
    {
         std::cout << "Cannot open the web cam" << std::endl;
         return -1;
    }

    cv::namedWindow("Control"); //create a window called "Control"

    cv::createTrackbar("LowH", "Control", &iLowH, 179); //Hue (0 - 179)
    cv::createTrackbar("HighH", "Control", &iHighH, 179);

    cv::createTrackbar("LowS", "Control", &iLowS, 255); //Saturation (0 - 255)
    cv::createTrackbar("HighS", "Control", &iHighS, 255);

    cv::createTrackbar("LowV", "Control", &iLowV, 255); //Value (0 - 255)
    cv::createTrackbar("HighV", "Control", &iHighV, 255);

    cv::Mat org;
    cv::Mat thd;
    cv::Mat out;
    cv::Mat homo;

#ifdef SETUP_MODE 
    bool bSuccess = cap.read(org); // read a new frame from video
    assert(bSuccess);
    homography(org, homo);
    cv::imshow("Homography result", homo);
    cv::waitKey();
#else 
    int frameCount = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
    int frameIndex = 0;
    while (1)
    {
        if (frameIndex == frameCount-1){  
            cap.set(cv::CAP_PROP_POS_FRAMES, 0);
            bool bSuccess = cap.read(org); // read a new frame from video
            assert(bSuccess);
        } else {
            bool bSuccess = cap.read(org); // read a new frame from video
            assert(bSuccess);
        }

        ++frameIndex;
        frameIndex = frameIndex%frameCount;
    
        cv::Mat ccd;
        homography(org, homo);
        ballDetection(homo, thd, ccd);

        /*********** Display ***********/

        cv::imshow("Thresholded Image", thd); //show the thresholded image
        cv::imshow("Original", org); //show the original image

        utils::mask(homo, out, thd);
        cv::imshow("out", out);
        cv::imshow("circles center detection", ccd);

        if (cv::waitKey(30) == 27) //wait for 'esc' key press for 30ms. If 'esc' key is pressed, break loop
        {
            std::cout << "esc key is pressed by user" << std::endl;
            break; 
        }
    }
#endif
}