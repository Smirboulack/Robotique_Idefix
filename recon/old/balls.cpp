#include "opencv2/imgcodecs.hpp"
#include <opencv2/imgproc.hpp>
#include "opencv2/core.hpp"
#include "opencv2/features2d.hpp"
#include <opencv2/core/utility.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/highgui.hpp>


#include <iostream>
#include <vector>

using namespace cv;
using namespace std;

void mask(Mat const& src, Mat & dst, Mat const& mask) 
{
    dst = src.clone();
    int rows = src.rows;
    int cols = src.cols;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (mask.at<uchar>(r, c) == 255) {
                dst.at<Vec3b>(r, c) = {255, 0, 255};
            }
        }
    }
}

Mat circleDetection(Mat const& src) 
{
    Mat canny_output;
    vector<vector<Point> > contours;
    vector<Vec4i> hierarchy;
    
    // detect edges using canny
    Canny(src, canny_output, 50, 150, 3);
    
    // find contours
    findContours(canny_output, contours, hierarchy, RETR_TREE, CHAIN_APPROX_SIMPLE, Point(0, 0));
    
    // get the moments
    vector<Moments> mu(contours.size());
    for( int i = 0; i<contours.size(); i++ ) { 
        mu[i] = moments( contours[i], false ); 
    }
    
    // get the centroid of figures.
    vector<Point2f> mc(contours.size());
    for( int i = 0; i<contours.size(); i++) { 
        mc[i] = Point2f( mu[i].m10/mu[i].m00 , mu[i].m01/mu[i].m00 ); 
    }
    
    // draw contours
    Mat drawing(canny_output.size(), CV_8UC3, Scalar(255,255,255));
    for( int i = 0; i<contours.size(); i++) {
        Scalar color = Scalar(167,151,0); // B G R values
        drawContours(drawing, contours, i, color, 2, 8, hierarchy, 0, Point());
        circle( drawing, mc[i], 4, color, -1, 8, 0 );
    }

    return drawing;
}

void ballDetection(Mat const& src, Mat & dst, Mat & ctr) 
{
    Mat hsv;

    int iLowH = 0;
    int iHighH = 179;

    int iLowS = 200; 
    int iHighS = 255;

    int iLowV = 105;
    int iHighV = 255;

    cvtColor(src, hsv, COLOR_BGR2HSV); //Convert the captured frame from BGR to HSV

    inRange(hsv, Scalar(iLowH, iLowS, iLowV), Scalar(iHighH, iHighS, iHighV), dst); //Threshold the image

    dilate(dst, dst, getStructuringElement(MORPH_ELLIPSE, Size(9, 9))); 

    /******** Center detection ********/

    ctr = circleDetection(dst);
}

// sat: ~202, val: ~76 (camera2)
// sat: ~202, val: ~120 (camera2)

int main( int argc, char** argv )
{
    const char* capture = (argc > 2) ? argv[2] : "../captures/device-03-0001.mkv";
 
    VideoCapture cap(capture); //capture the video from web cam
    if ( !cap.isOpened() )  // if not success, exit program
    {
         cout << "Cannot open the web cam" << endl;
         return -1;
    }

    const char* imgname = (argc > 1) ? argv[1] : "../images/camera1.jpg";
    Mat src = imread(imgname, 1); 
    if (src.empty()) { std::cout << "Error loading src \n"; return -1; }

    int bf = 21, md = 7;
    Mat flt, tmp;
    // bilateralFilter(src, tmp, bf, bf, bf);
    medianBlur(src, flt, md);

    namedWindow("Control", WINDOW_AUTOSIZE); //create a window called "Control"

    int iLowH = 0;
    int iHighH = 179;

    int iLowS = 200; 
    int iHighS = 255;

    int iLowV = 105;
    int iHighV = 255;

    //Create trackbars in "Control" window
    createTrackbar("LowH", "Control", &iLowH, 179); //Hue (0 - 179)
    createTrackbar("HighH", "Control", &iHighH, 179);

    createTrackbar("LowS", "Control", &iLowS, 255); //Saturation (0 - 255)
    createTrackbar("HighS", "Control", &iHighS, 255);

    createTrackbar("LowV", "Control", &iLowV, 255); //Value (0 - 255)
    createTrackbar("HighV", "Control", &iHighV, 255);

    Mat org = flt;
    Mat thd;
    Mat out;

    //get the time interval of consecutive frames in milliseconds to achieve the frame rate of the video 

    //get the total frame count of the video
    int frameCount = static_cast<int>(cap.get(CAP_PROP_FRAME_COUNT));
    int frameIndex = 0;
    while (true)
    {
        // Mat imgOriginal;
        // resize(org, org, cv::Size(org.cols/2, org.rows/2), cv::INTER_LINEAR);
        
        if (frameIndex == frameCount-1){  
            cap.set(CAP_PROP_POS_FRAMES, 0);
            // cap.set(CAP_PROP_POS_AVI_RATIO, 0);
            bool bSuccess = cap.read(org); // read a new frame from video
            assert(bSuccess);
        } else {
            bool bSuccess = cap.read(org); // read a new frame from video
            assert(bSuccess);
        }

        ++frameIndex;
        frameIndex = frameIndex%frameCount;
    
        Mat ccd;
        ballDetection(org, thd, ccd);

        /*********** Display ***********/

        imshow("Thresholded Image", thd); //show the thresholded image
        imshow("Original", org); //show the original image

        mask(org, out, thd);
        imshow("out", out);
        imshow("circles center detection", ccd);

        if (waitKey(30) == 27) //wait for 'esc' key press for 30ms. If 'esc' key is pressed, break loop
        {
            cout << "esc key is pressed by user" << endl;
            break; 
        }
    }

    // GaussianBlur(thd, out, Size(31, 31), 0);

    mask(org, out, thd);

    imshow("out", out);
    waitKey();

   return 0;

}
