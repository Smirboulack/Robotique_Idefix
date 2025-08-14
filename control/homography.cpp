#include <opencv2/opencv.hpp>
#include <vector>

using namespace cv;

int main(int argc, char ** argv) {

    
    Mat img1 = imread("1.jpg");
    Mat img2 = imread("2.jpg");
    Mat img3 = imread("3.jpg");
    Mat img4 = imread("4.jpg");
    
    Ptr<Feature2D> featureDetector = ORB::create();
    std::vector<KeyPoint> keypoints1, keypoints2, keypoints3, keypoints4;
    Mat descriptors1, descriptors2, descriptors3, descriptors4;
    featureDetector->detectAndCompute(img1, noArray(), keypoints1, descriptors1);
    featureDetector->detectAndCompute(img2, noArray(), keypoints2, descriptors2);
    featureDetector->detectAndCompute(img3, noArray(), keypoints3, descriptors3);
    featureDetector->detectAndCompute(img4, noArray(), keypoints4, descriptors4);

    std::vector<DMatch> matches12, matches23, matches34, matches41;

    BFMatcher matcher;
    matcher.match(descriptors1, descriptors2, matches12);
    matcher.match(descriptors2, descriptors3, matches23);
    matcher.match(descriptors3, descriptors4, matches34);
    matcher.match(descriptors4, descriptors1, matches41);

    std::vector<Mat> homographies;
    for (const auto& matches : {matches12, matches23, matches34, matches41}) {
    std::vector<Point2f> srcPoints, dstPoints;
    for (const auto& match : matches) {
        srcPoints.push_back(keypoints1[match.queryIdx].pt);
        dstPoints.push_back(keypoints2[match.trainIdx].pt);
    }

    Mat homography = findHomography(srcPoints, dstPoints, RANSAC, 5.0);
    homographies.push_back(homography);
    }

    Mat warpedImage1, warpedImage2, warpedImage3, warpedImage4;

    warpPerspective(img1, warpedImage1, homographies[0], Size(img1.cols, img1.rows));
    warpPerspective(img2, warpedImage2, homographies[1], Size(img2.cols, img2.rows));
    warpPerspective(img3, warpedImage3, homographies[2], Size(img3.cols, img3.rows));
    warpPerspective(img4, warpedImage4, homographies[3], Size(img4.cols, img4.rows));

    Mat_<uchar> warpedImage1_uchar(warpedImage1);
    Mat_<uchar> warpedImage2_uchar(warpedImage2);
    Mat_<uchar> warpedImage3_uchar(warpedImage3);
    Mat_<uchar> warpedImage4_uchar(warpedImage4);

    // Trouver la taille minimum englobante des images warppées
    Rect boundingRect;


    return 0;
}