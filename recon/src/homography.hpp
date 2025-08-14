#pragma once

#include "utils.hpp"

#define SERVER;

namespace recon {
enum Mode { SETUP = 0, RECON };

inline void ReadDataSet(cv::Mat &img, std::string const &title,
                        std::vector<cv::Point> &ptsSrc,
                        std::vector<cv::Point> &ptsDst) {
  std::string data_src = "../data/" +  title + "_src.txt";
  std::string data_dst = "../data/" +  title + "_dst.txt";
  ptsSrc.clear();
  ptsDst.clear();
  utils::ReadCoords(ptsSrc, data_src);
  utils::ReadCoords(ptsDst, data_dst);

  if (ptsSrc.size() < 1 || ptsDst.size() < 1)
    return;
  if (ptsSrc.size() != ptsDst.size())
    return;

  for (int i = 0; i < ptsSrc.size(); ++i) {
    utils::DrawCircle(img, ptsSrc.at(i), {255, 0, 255}, 3);
    utils::DrawCircle(img, ptsDst.at(i), {255, 0, 255}, 3);
    cv::line(img, ptsSrc.at(i), ptsDst.at(i), {255, 0, 255}, 1, cv::LINE_8);
  }
}

inline void ComputeHomographyFromDataset(
  cv::Mat& img, 
  std::string const& dataset,
  cv::Size size={512, 512}) 
{
  utils::HomographyVertices vertices;
  vertices = utils::ParseDataset(dataset);

  cv::resize(img, img, size);
  cv::Point2i resolution = cv::Point2i(img.cols, img.rows);

  std::vector<cv::Point2i> srcVertices = 
    utils::GetResolutionCoords(vertices._src, resolution);
  std::vector<cv::Point2i> dstVertices = 
    utils::GetResolutionCoords(vertices._dst, resolution);

  assert(!srcVertices.empty() && !dstVertices.empty());
  cv::Mat h = cv::findHomography(srcVertices, dstVertices);
  cv::warpPerspective(img, img, h, img.size());
}

inline void ComputeHomography(cv::Mat &img, std::string const &title, cv::Point const& center, const int radius) {
  cv::Mat tmp = img.clone();
  std::vector<cv::Point> ptsSrc, ptsDst;
  ReadDataSet(tmp, title, ptsSrc, ptsDst);
  cv::Mat h = cv::findHomography(ptsSrc, ptsDst);
  cv::warpPerspective(img, img, h, img.size());

  // crop image
  int xmin = center.x - radius;
  int xmax = center.x + radius;
  int ymin = center.y - radius;
  int ymax = center.y + radius;
  img = img(cv::Range(ymin,ymax), cv::Range(xmin,xmax));
  cv::Size size = {512, 512};
  cv::resize(img, img, size);
  // cv::imshow("img", img);
  // cv::waitKey();
}

inline void BuildDataSet(cv::Mat &img, std::string const &title) {
  utils::CallbackParams cbp;
  cv::Mat tmp = img.clone();
  cbp._img = tmp;
  cbp._outputSrc = "../data/" +  title + "_src.txt";
  cbp._outputDst = "../data/" + title + "_dst.txt";

  cv::namedWindow(title);
  cv::setMouseCallback(title, utils::SaveMousePosCB, (void *)&cbp);

  int radius = std::min(img.rows / 2, img.cols / 2);
  cv::Point center(img.cols / 2, img.rows / 2);
  utils::DrawIcosagon(tmp, center, radius);

  int sideLength = radius;
  utils::DrawSquare(tmp, center, sideLength);

  std::vector<cv::Point> ptsSrc, ptsDst;
  while (1) {
    cv::imshow(title, tmp);
    ReadDataSet(tmp, title, ptsSrc, ptsDst);
    if (cv::waitKey(10) == 27)
      break;
  }

  cv::Mat hm;
  ComputeHomography(hm, title, center, radius);
}

inline void Homography(cv::Mat const &src, std::vector<cv::Mat> &dst) {
  assert(!src.empty());

  dst.resize(4);

  int width = src.cols;
  int height = src.rows;

  cv::Rect topLeftRect(0, 0, width / 2, height / 2);
  cv::Rect topRightRect(width / 2, 0, width / 2, height / 2);
  cv::Rect bottomLeftRect(0, height / 2, width / 2, height / 2);
  cv::Rect bottomRightRect(width / 2, height / 2, width / 2, height / 2);

  dst[0] = src(topLeftRect).clone();         // bottom
  dst[1] = src(topRightRect).clone();       // right
  dst[2] = src(bottomLeftRect).clone();   // left
  dst[3] = src(bottomRightRect).clone(); // top

#ifdef SERVER
    ComputeHomographyFromDataset(dst[0], "./dataset/vertices-norm-0001.txt");
    ComputeHomographyFromDataset(dst[1], "./dataset/vertices-norm-0002.txt");
    ComputeHomographyFromDataset(dst[2], "./dataset/vertices-norm-0003.txt");
    ComputeHomographyFromDataset(dst[3], "./dataset/vertices-norm-0000.txt");
#else
    ComputeHomographyFromDataset(dst[0], "../dataset/vertices-norm-0000.txt");
    ComputeHomographyFromDataset(dst[1], "../dataset/vertices-norm-0001.txt");
    ComputeHomographyFromDataset(dst[2], "../dataset/vertices-norm-0002.txt");
    ComputeHomographyFromDataset(dst[3], "../dataset/vertices-norm-0003.txt");
#endif

  // cv::Mat blend1, blend2, temp; 
  // double alpha = 0.5, beta = 1.0 - alpha;
  // utils::Blend(topLeft, alpha, topRight, beta, blend1);
  // utils::Blend(bottomLeft, alpha, bottomRight, beta, blend2);
  // utils::Blend(blend1, alpha, blend2, beta, temp);

  // cv::Size size = {var::OUTPUT_WIDTH, var::OUTPUT_HEIGHT};
  // cv::resize(temp, dst, size);

  // cv::Mat topBot, leftRight;
  // cv::vconcat(bottomRight, topLeft, topBot);
  // cv::vconcat(topRight, bottomLeft, leftRight);
  // cv::hconcat(topBot, leftRight, temp);

  // cv::Size size = {var::OUTPUT_WIDTH, var::OUTPUT_HEIGHT};
  // cv::resize(temp, dst, size);
}
}; // namespace recon
