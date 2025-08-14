#pragma once

#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>

#include <set>
#include <vector>

#include "global_vars.hpp"
#include "utils.hpp"

namespace recon {

struct BallInfo {
  cv::Point _position;
  int _iColor;
};

inline void ColorDetection(cv::Mat const &src, cv::Mat &dst, cv::Scalar lowBound,
                          cv::Scalar highBound, int opElem=0, int morphElem=2, int morphSize=5) 
{
  dst = cv::Mat::zeros(src.size(), CV_8UC1);

  cv::Mat hsv;

  cv::cvtColor(src, hsv,cv::COLOR_BGR2HSV); 

  cv::inRange(hsv, lowBound, highBound, dst); 

  int operation = opElem + 2;
  cv::Mat element = cv::getStructuringElement(
    morphElem, {2 * morphSize + 1, 2 * morphSize + 1}
  );

  cv::morphologyEx(dst, dst, cv::MORPH_OPEN, element); // ouverture 
  cv::dilate(dst, dst, element, cv::Point(-1,-1), 3);
}

inline void RedBallDetection(cv::Mat const& src, cv::Mat& dst, int opElem=0, int morphElem=2, int morphSize=2) {
  ColorDetection(src, dst, var::RED_LOWERB1, var::RED_UPPERB1, opElem, morphElem, morphSize);
  ColorDetection(src, dst, var::RED_LOWERB2, var::RED_UPPERB2, opElem, morphElem, morphSize);
}

inline void BlueBallDetection(cv::Mat const& src, cv::Mat& dst, int opElem=0, int morphElem=2, int morphSize=2) {
  ColorDetection(src, dst, var::BLUE_LOWERB, var::BLUE_UPPERB, opElem, morphElem, morphSize);
}

inline void RobotDetection(cv::Mat const& src, cv::Mat& dst) {
  ColorDetection(src, dst, var::PURPLE_LOWERB, var::PURPLE_UPPERB);
}

const float EPSILON = POW2(100.f);
template <int n>
inline void CircleDetection(cv::Mat const &src, cv::Mat & dst, utils::positionset<n> & positions) {
  cv::Mat cannyEdge;
  cv::Canny(src, cannyEdge, 50, 240);

  std::vector<cv::Vec3f> circles;
  cv::HoughCircles(cannyEdge, circles, cv::HOUGH_GRADIENT, 1, 10, 10, 20, 10, 100);

  cv::Point2f center = {var::OUTPUT_WIDTH * 0.5, var::OUTPUT_HEIGHT * 0.5};

  if (!circles.empty()) {
    for (int c = 0; c < circles.size(); ++c) {
      cv::Point2f pos(cvRound(circles[c][0]), cvRound(circles[c][1]));
      
      if (utils::Distance2(pos, center) < var::PIXEL_RADIUS_2 - EPSILON) {
        int radius = cvRound(circles[c][2]);
        cv::circle(dst, pos, 8, 255, cv::FILLED, cv::LINE_8);
        positions.insert(pos);
      }
    }
  }
}

inline std::vector<cv::Point2f> ShapeDetection(cv::Mat const &src, cv::Mat &dst) {
  cv::Mat cannyOutput;
  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::Vec4i> hierarchy;

  // detect edges using canny
  cv::Canny(src, cannyOutput, 50, 150, 3);

  // find contours
  cv::findContours(cannyOutput, contours, hierarchy, cv::RETR_TREE,
               cv::CHAIN_APPROX_SIMPLE, {0, 0});

  // cv::morphologyEx();
  // get the moments
  std::vector<cv::Moments> mu(contours.size());
  for (int i = 0; i < contours.size(); ++i) {
    mu[i] = cv::moments(contours[i], false);
  }

  float w = src.cols;
  float h = src.rows;
  float sh = src.rows * .5f;
  float sw = src.cols * .5f;
  cv::Point2f center = {sw, sh};

  // get the centroid of figures.
  std::vector<cv::Point2f> mc;
  for (int i = 0; i < contours.size(); i += 2) {
    cv::Point2f p = {static_cast<float>(mu[i].m10 / mu[i].m00),
                     static_cast<float>(mu[i].m01 / mu[i].m00)};

    // int x = p.x, y = p.y;
    // utils::MovePixelToQuarter(x, y, w, h);

    // is the detected point within the icosagone 
    if (utils::Distance2({static_cast<float>(p.x), 
                          static_cast<float>(p.y)},
                         center) < var::PIXEL_RADIUS_2 - EPSILON) {
      auto pt = p;
      mc.push_back(p);
    }
  }

  // draw contours
  dst = cv::Mat::zeros(src.size(), CV_8UC1);
  for (int i = 0; i < mc.size(); i++) {
    // cv::drawContours(drawing, contours, i, color, 2, 8, hierarchy, 0,
    // cv::Point());
    cv::circle(dst, mc[i], 4, 255, -1, 8, 0);
  }

  return mc;
}


// inline std::vector<utils::robotinfo> RobotPositionDetection(cv::Mat const& src, cv::Mat& dst) {
//   std::vector<utils::robotinfo> res;
//   utils::colorset colors = {
//     {0, {var::PURPLE_LOWERB, var::PURPLE_UPPERB}},
//     {1, {var::YELLOW_LOWERB, var::YELLOW_UPPERB}},
//     {2, {var::ORANGE_LOWERB, var::ORANGE_UPPERB}},
//     {3, {var::PINK_LOWERB, var::PINK_UPPERB}},
//     {4, {var::BROWN_LOWERB, var::BROWN_UPPERB}},
//     {5, {var::CYAN_LOWERB, var::CYAN_UPPERB}},
//     {6, {var::MAGENTA_LOWERB, var::MAGENTA_UPPERB}},
//     {7, {var::GREEN_LOWERB, var::GREEN_UPPERB}}
//   };

//   for (auto color : colors) {
//     utils::positionset points;
//     cv::Scalar lowerb = color.second.first;
//     cv::Scalar upperb = color.second.second;
//     cv::Mat temp;
//     ColorDetection(src, temp, lowerb, upperb);
//     CircleDetection(temp, dst, points);
//     // utils::Mask(src, dst, msk, {255,255,0});
//     if (!points.empty()) {
//       cv::Point2f position;
//       position = utils::MeanPositions(points);
//       res.push_back({color.first, position});
//     }
//   }

//   // std::cout << res.size() << std::endl;
//   return res;
// }
}; // namespace recon
