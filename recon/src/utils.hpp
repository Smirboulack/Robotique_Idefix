#pragma once

#include <cmath>
#include <fstream>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>

#include "global_vars.hpp"

namespace recon {
namespace utils {

using colorbound = std::pair<cv::Scalar,cv::Scalar>;
using colorinfo = std::pair<int, colorbound>; 
using colorset = std::vector<colorinfo>; 
using robotinfo = std::pair<int, cv::Point2f>; 
using ballinfo = std::pair<int, cv::Point2f>; 

struct CallbackParams {
  cv::Mat _img;
  std::string _outputSrc;
  std::string _outputDst;
};

inline void ClearFile(std::string filepath) {
  std::ofstream ofs;
  ofs.open(filepath, std::ofstream::out | std::ofstream::trunc);
  ofs.close();
}

inline void WriteCoords(int x, int y, std::string const &output) {
  std::ofstream myfile;
  myfile.open(output, std::ofstream::app);
  myfile << x;
  myfile << ' ';
  myfile << y;
  myfile << '\n';
  myfile.close();
}


inline void WriteCoords(std::vector<cv::Point2f> positions, int iCol, std::string const &output) {
  std::ofstream myfile;
  myfile.open(output, std::ofstream::app);
  for (auto& pos : positions) {
    myfile << pos.x;
    myfile << ' ';
    myfile << pos.y;
    myfile << ' ';
    myfile << iCol;
    myfile << '\n';
  }
  myfile.close();
}



struct HomographyVertices {
  // wc : world coords
  // pc : picture coords
  std::vector<cv::Point2d> _src;
  std::vector<cv::Point2d> _dst;
};

// retrieve data from file 
inline HomographyVertices ParseDataset(std::string const& filepath) {
  std::ifstream in(filepath, std::ofstream::in); 

  HomographyVertices result;

  double xi, yi, Xi, Yi;
  while (in >> xi >> yi >> Xi >> Yi) {
    if (xi > 0 && yi > 0 && Xi > 0 && Yi > 0) {
      result._src.push_back(cv::Point2d( Xi, Yi ));
      result._dst.push_back(cv::Point2d( xi, yi ));
    }
  }

  return result;
}

// convert normalized coordinates to resolution picture
inline std::vector<cv::Point2i> GetResolutionCoords(
  std::vector<cv::Point2d> const& vertices, cv::Point2i resolution
) 
{
  std::vector<cv::Point2i> result;
  for (auto & vertex : vertices) {
    // std::cout << "vertex: " << vertex << ' ';
    cv::Point2i v = { 
      static_cast<int>(vertex.x*resolution.x), 
      static_cast<int>(vertex.y*resolution.y) 
    };
    // std::cout << '\n';

    result.push_back(v);
  }

  return result;
}

// bounding box
inline void Bound(
  std::vector<cv::Point2i> const& vertices, 
  int& xmin, int& xmax, int& ymin, int& ymax
) 
{
  for (auto & vertex : vertices) {
    if (vertex.x < xmin) xmin = vertex.x; 
    if (vertex.x > xmax) xmax = vertex.x; 
    if (vertex.y < ymin) ymin = vertex.y; 
    if (vertex.y > ymax) ymax = vertex.y; 
  }
}

inline void ReadCoords(std::vector<cv::Point> &points,
                       std::string const &input) {
  std::ifstream in(input, std::ofstream::in);

  float x, y;
  while (in >> x >> y) {
    points.push_back({static_cast<int>(x), static_cast<int>(y)});
  }
}

inline void DrawCircle(cv::Mat &img, cv::Point const &center,
                       cv::Scalar const &color, int radius = 4) {
  cv::circle(img, center, radius, color, cv::FILLED, cv::LINE_8);
}

inline void DrawSquare(cv::Mat &img, cv::Point center, int side_length) {
  int half_side = side_length / 2;
  cv::Point top_left(center.x - half_side, center.y - half_side);
  cv::Point bottom_right(center.x + half_side, center.y + half_side);

  cv::rectangle(img, top_left, bottom_right, {255, 0, 0}, 2);
}

inline void DrawIcosagon(cv::Mat &img, cv::Point center, int radius) {
  int numEdges = 20;
  std::vector<cv::Point> pts;

  double angleIncrement = 2 * M_PI / numEdges;
  double currentAngle = -angleIncrement * 0.5;

  DrawCircle(img, center, {0, 255, 0});

  for (int i = 0; i < numEdges; ++i) {
    int x = center.x + int(radius * cos(currentAngle));
    int y = center.y + int(radius * sin(currentAngle));
    pts.emplace_back(cv::Point(x, y));
    DrawCircle(img, {x, y}, {0, 255, 0}, 2);
    currentAngle += angleIncrement;
  }

  polylines(img, pts, true, {0, 255, 0}, 1);
}

inline void SaveMousePosCB(int event, int x, int y, int flags, void *params) {
  CallbackParams *cbp = (CallbackParams *)params;
  if (event == cv::EVENT_LBUTTONDOWN) {
    WriteCoords(x, y, cbp->_outputSrc);
    DrawCircle(cbp->_img, {x, y}, {255, 0, 0}, 4);
  } else if (event == cv::EVENT_RBUTTONDOWN) {
    WriteCoords(x, y, cbp->_outputDst);
    DrawCircle(cbp->_img, {x, y}, {0, 0, 255}, 4);
  }
}

inline bool Within(cv::Point pos, cv::Point min, cv::Point max) {
  return pos.x >= min.x && pos.x < max.x && pos.y >= min.y && pos.y < max.y;
}

inline void Mask(cv::Mat const &src, cv::Mat &dst, cv::Mat const &msk, cv::Vec3b const& color={255,0,255}) {
  int rows = src.rows;
  int cols = src.cols;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      if (msk.at<uchar>(r, c) == 255) {
        dst.at<cv::Vec3b>(r, c) = color;
      }
    }
  }
}

inline float Distance2(cv::Point2f const& a, cv::Point2f const& b) {
  return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y);
}

inline float Distance(cv::Point2f const& a, cv::Point2f const& b) {
  return std::sqrt(Distance2(a, b));
}

// struct PointComp {
//   bool operator()(cv::Point2f const& a, cv::Point2f const& b) const {
//     float d0 = Distance2(a, {0, 0}); 
//     float d1 = Distance2(b, {0, 0});
//     float d2 = Distance2(a, b);
//     return d0 < d1 && d2 > 64; 
//   }
// };

template <int n>
struct PointComp {
  bool operator()(cv::Point2f const& a, cv::Point2f const& b) const {
    float d0 = Distance2(a, {0, 0}); 
    float d1 = Distance2(b, {0, 0});
    float d2 = Distance2(a, b);
    // if (n > 64) 
    //   std::cout << "epsilon : " << n << ", a : " << a << ", b : " << b << ", d2 : " << d2 << std::endl;

    return d0 < d1 && d2 > n; 
  }
};

template <int n>
using positionset = std::set<cv::Point2f, PointComp<n>>;

template <int n>
using positionset_it = typename positionset<n>::iterator;

inline void MovePixelToQuarter(int &x, int &y, const int w, const int h) {
  if (Within({x, y}, {0, static_cast<int>(h * .5f)},
             {static_cast<int>(w * .5f), h})) { // bot left
    y -= h * .5f;
  } else if (Within({x, y}, {static_cast<int>(w * .5f), 0},
                    {w, static_cast<int>(h * .5f)})) { // top right
    x -= w * .5f;
  } else if (Within({x, y},
                    {static_cast<int>(w * .5f), static_cast<int>(h * .5f)},
                    {w, h})) { // bot right
    x -= w * .5f;
    y -= h * .5f;
  }
}

inline cv::Point2f Image2World(int x, int y, const int w, const int h) {
  assert(Within({x, y}, {0, 0}, {w, h}));

  float sw = w * 0.5f;  // semi-width
  float sh = h * 0.5f;  // semi-height
  // float qw = sw * 0.5f; // quarter-width
  // float qh = sh * 0.5f; // quarter-height

  // MovePixelToQuarter(x, y, w, h);

  float px = x, py = y; // ball position

  float pxrad = var::PIXEL_RADIUS;
  float cmrad = var::REAL_RADIUS_VAL;
  float cmpp = cmrad / pxrad; // cm per pixel 

  float dx = sw;
  float dy = sh;

  // convert image coordinate system 
  // to world coordinate system
  px = px - dx;
  py = -1 * (py - dy);

  // convert pixel unit coords into cm unit coords
  px = px * cmpp;
  py = py * cmpp;

  return {std::round(px), std::round(py)};
}

inline void CheckCoordMPCB(int event, int x, int y, int flags, void *params) {
  cv::Size *size = (cv::Size *)params; 
  assert(size->width > 0 && size->height > 0);
  if (event == cv::EVENT_LBUTTONDOWN) {
    cv::Point2f pos = Image2World(x, y, size->height, size->width);
    std::cout << "Position dans l'image : " << x << " " << y << std::endl;
    std::cout << "Position dans le monde : " << pos << std::endl;
  }
}

inline double BlendChannel(const double src1, const double src2) {
  double sumB = src1 + src2;
  double div = 1.0 / sumB;
  double alphaB = src1 * div;
  double betaB = src2 * div;

  return src1 * alphaB + src2 * betaB - 0.5;
}

inline void Blend(cv::Mat const& src1, double alpha, cv::Mat const& src2, double beta, cv::Mat & dst) {
  if (dst.empty()) 
    dst = cv::Mat::zeros(src1.size(), src1.type());

  int rows = src1.rows;
  int cols = src1.cols;

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      cv::Vec3b pixelSrc1 = src1.at<cv::Vec3b>(r, c);
      cv::Vec3b pixelSrc2 = src2.at<cv::Vec3b>(r, c);

      cv::Vec3b &pixelDst = dst.at<cv::Vec3b>(r, c);

      pixelDst[0] = BlendChannel(pixelSrc1[0], pixelSrc2[0]);
      pixelDst[1] = BlendChannel(pixelSrc1[1], pixelSrc2[1]);
      pixelDst[2] = BlendChannel(pixelSrc1[2], pixelSrc2[2]);
    }
  }
}

inline double angle( cv::Point pt1, cv::Point pt2, cv::Point pt0 ) {
    double dx1 = pt1.x - pt0.x;
    double dy1 = pt1.y - pt0.y;
    double dx2 = pt2.x - pt0.x;
    double dy2 = pt2.y - pt0.y;
    return (dx1*dx2 + dy1*dy2)/sqrt((dx1*dx1 + dy1*dy1)*(dx2*dx2 + dy2*dy2) + 1e-10);
}

template <int n>
inline void ConvertPositionI2W(positionset<n> const& src, positionset<n> & dst, std::string const& msg="", bool debug=false) {
  dst.clear();
  for (auto& pos : src) {
    auto newPos = utils::Image2World(pos.x, pos.y, var::OUTPUT_WIDTH, var::OUTPUT_HEIGHT);
    dst.insert(newPos);  
    if (debug) std::cout << msg << newPos << std::endl;
  }
}

template <int n>
inline cv::Point2f MeanPositions(utils::positionset<n> & positions) {
  if (positions.empty()) return {-1000, -1000};

  cv::Point2f ret = { 0.f, 0.f }; 
  for (auto const& pos : positions) {
    ret += pos;
  }

  ret.x /= positions.size();
  ret.y /= positions.size();

  return ret;
}

constexpr float E =  5.f;
inline bool EqualFloat(float x, float y) {
  return x > y - E && x < y + E;  
}

inline bool EqualPosition(cv::Point2f const& p0, cv::Point2f const& p1) {
  return EqualFloat(p0.x, p1.x) && EqualFloat(p0.y, p1.y);
}

template <int n>
inline void CheckAndStorePositions(
  utils::positionset<n> const& src0, 
  utils::positionset<n> const& src1,
  utils::positionset<n> & dst
) {
  dst.clear();
  for (auto it0 = src0.begin(); it0 != src0.end(); ++it0) {
    bool found = false;
    for (auto it1 = src1.begin(); it1 != src1.end(); ++it1) {      
      if (EqualPosition(*it0, *it1)) {
        found = true;
        break;
      }
    }

    if (found) dst.insert(*it0);
  }
}

inline void CheckAndStorePosition(
  cv::Point2f const& src0, 
  cv::Point2f const& src1,
  cv::Point2f & dst
) {
  if (EqualPosition(src0, src1)) {
    dst = src0;
  } else {
    dst = src1;
  }
}

constexpr float RADIUS2 = POW2(15.0f); 

inline void RemoveCloseObject(
  std::vector<cv::Point2f> const& src, 
  std::vector<cv::Point2f> & dst, 
  cv::Point2f const& o) 
{  
  std::vector<cv::Point2f> temp;
  for (auto const& p : src) {
    if (Distance2(p, o) > RADIUS2) {
      temp.push_back(p);
    }
  }

  dst = temp;
}

inline float Length2(cv::Point2f p) {
  return p.x*p.x+p.y*p.y;
}

inline float Length(cv::Point2f p) {
  return std::sqrt(Length2(p));
}

inline cv::Point2f Normalize(cv::Point2f const& p) {
  cv::Point2f ret = p;
  ret.x /= Length(p);
  ret.y /= Length(p);

  return ret;
} 

inline cv::Point2f Direction(cv::Point2f const& a, cv::Point2f const& b) {
  cv::Point2f dir = { 0.f, 0.f };
  dir.x = b.x - a.x;
  dir.y = b.y - a.y;

  return Normalize(dir);
}

}; // namespace utils
}; // namespace recon
