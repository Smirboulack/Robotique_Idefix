#pragma once

#include "ball.hpp"
#include "cube.hpp"
#include "homography.hpp"
#include "utils.hpp"

#define R_EPSILON 64
#define B_EPSILON 64

class Viewer {
public:
  virtual ~Viewer() = default;
  void Process(cv::Mat const& img, bool display = true) {
    Compute(img);
    if (display) {
      Show();
    }
  }

  virtual void Control() = 0;
protected:
  virtual void Compute(cv::Mat const&) = 0;
  virtual void Show() = 0;
};

struct Data {
  cv::Mat _src; // input image
  std::vector<cv::Mat> _hmy; // Homography
  cv::Mat _bll; // ball detection
  std::vector<cv::Mat> _rbll; // red ball detection
  std::vector<cv::Mat> _bbll; // blue ball detection
  std::vector<cv::Mat> _rbt; // robot detection
  cv::Mat _orbt; // robot detection
  cv::Mat _cbe; // cube detection
  cv::Mat _msk; // circles center
  cv::Mat _dst; // output image
};

namespace recon {
namespace app {
class ReconViewer : public Viewer {
public:
  ReconViewer(bool debug=false) : m_debug(debug) {}
  ~ReconViewer()=default;

  inline utils::positionset<B_EPSILON> const& RedBallPositions() const { return m_redFinal; }
  inline utils::positionset<B_EPSILON> const& BlueBallPositions() const { return m_blueFinal; }
  inline std::list<recon::utils::robotinfo> const& RobotPositions() const { return m_robotPositions; }

  void Control() override {
    cv::namedWindow("Control");

    cv::createTrackbar("LowH", "Control", &m_iLowH, 179);
    cv::createTrackbar("HighH", "Control", &m_iHighH, 179);

    cv::createTrackbar("LowS", "Control", &m_iLowS, 255);
    cv::createTrackbar("HighS", "Control", &m_iHighS, 255);

    cv::createTrackbar("LowV", "Control", &m_iLowV, 255);
    cv::createTrackbar("HighV", "Control", &m_iHighV, 255);
  
    cv::createTrackbar("Operator:\n 0: Opening - 1: Closing \n 2: Gradient - 3: Top Hat \n 4: Black Hat", "Control", &m_opElem, 4);
    cv::createTrackbar("Element:\n 0: Rect - 1: Cross - 2: Ellipse", "Control", &m_morphElem, 2);
    cv::createTrackbar("Kernel size:\n 2n +1", "Control", &m_morphSize, 21);
    cv::createTrackbar("Gamma correction", "Control", &m_gamma_cor, 200);
  }

  void Compute(cv::Mat const& img) override {
    /***********************PROCESS INPUT IMG*********************/
    cv::bilateralFilter(img, m_data._src, 9, 75, 75, cv::BORDER_DEFAULT);

    // m_data._src = img;

    m_data._dst = cv::Mat::zeros(
      {recon::var::OUTPUT_WIDTH, recon::var::OUTPUT_HEIGHT}, CV_8UC1
    );

    recon::Homography(m_data._src, m_data._hmy);

    utils::positionset<B_EPSILON> newPositions;
    utils::positionset<R_EPSILON> robotPositions;

    std::cout << "\x1B[2J\x1B[H";
    /***********************RED BALLS DETECTION*********************/
    newPositions = Detection<B_EPSILON>(
      m_data._rbll,
      var::RED_LOWERB2, var::RED_UPPERB2,
      // var::RED_LOWERB1, var::RED_UPPERB1,
      m_opElem, m_morphElem, m_morphSize
    );

    if (m_frameIndex%m_frameDelta != 0) {
      auto oldPositions = m_redPositions;
      utils::positionset<B_EPSILON> temp;
      if (!newPositions.empty()) {
        utils::CheckAndStorePositions<B_EPSILON>(oldPositions, newPositions, temp);
        if (!temp.empty()) {
          utils::ConvertPositionI2W<B_EPSILON>(temp, m_redFinal, "Red : ", m_debug);
        }
      }
    } else {
      m_redPositions = newPositions;
    }

    /***********************BLUE BALLS DETECTION**********************/
    newPositions = Detection<B_EPSILON>(
      m_data._bbll,
      var::BLUE_LOWERB, var::BLUE_UPPERB,
      m_opElem, m_morphElem, m_morphSize
    );

    if (m_frameIndex%m_frameDelta != 0) {
      auto oldPositions = m_bluePositions;
      if (!newPositions.empty()) {
        utils::positionset<B_EPSILON> temp;
        utils::CheckAndStorePositions<B_EPSILON>(oldPositions, newPositions, temp);
        if (!temp.empty()) {
          utils::ConvertPositionI2W<B_EPSILON>(temp, m_blueFinal, "Blue : ", m_debug);
        }
      }
    } else {
      m_bluePositions = newPositions;
    }

    // /*************************ROBOT DETECTION*************************/

    cv::Scalar lowerb, upperb;
    lowerb = {(double)m_iLowH, (double)m_iLowS, (double)m_iLowV};
    upperb = {(double)m_iHighH, (double)m_iHighS, (double)m_iHighV};
    utils::colorset colors = {
      // {0, {lowerb, upperb}},
      {0, {var::PURPLE_LOWERB, var::PURPLE_UPPERB}},
      // {1, {var::YELLOW_LOWERB, var::YELLOW_UPPERB}},
      // {2, {var::ORANGE_LOWERB, var::ORANGE_UPPERB}},
      // {3, {var::PINK_LOWERB, var::PINK_UPPERB}},
      // {4, {var::BROWN_LOWERB, var::BROWN_UPPERB}},
      // {5, {var::CYAN_LOWERB, var::CYAN_UPPERB}},
      // {6, {var::MAGENTA_LOWERB, var::MAGENTA_UPPERB}},
      // {7, {var::GREEN_LOWERB, var::GREEN_UPPERB}}
    };

    
    m_robotPositions.clear();
    for (auto & c : colors) {
      auto bounds = c.second;
      robotPositions = Detection<R_EPSILON>(
        m_data._rbt, 
        bounds.first, bounds.second, 
        m_opElem, m_morphElem, m_morphSize
      );

      cv::Point2f pos = utils::MeanPositions(robotPositions);

      // if (!robotPositions.empty()) {
      if (pos.x > -1000) {  
        auto currentPos = utils::Image2World(pos.x, pos.y, var::OUTPUT_WIDTH, var::OUTPUT_HEIGHT);
        // utils::positionset<R_EPSILON> temp; 
        // std::string str = "Robot " + std::to_string(c.first);
        // utils::ConvertPositionI2W<R_EPSILON>(robotPositions, temp, str, m_debug);
        // for (auto & e : temp) {
          // m_robotPositions.push_back({c.first, e});
        cv::Point2f finalPos; 
        utils::CheckAndStorePosition(m_robotLastPos, currentPos, finalPos);
        std::cout << "Robot 0 : " << finalPos << std::endl;
        m_robotLastPos = finalPos;
        m_robotPositions.push_back({c.first, m_robotLastPos});
        // }
      }
    }

    m_frameIndex = (m_frameIndex + 1) % m_frameDelta;
  }

private:
  void Show() override {
    // cv::imshow("Input", m_data._src);
    // cv::imshow("H0: ", m_data._hmy[0]);
    // cv::imshow("H1", m_data._hmy[1]);
    cv::imshow("H2", m_data._hmy[2]);
    cv::imshow("H3", m_data._hmy[3]);
    // cv::imshow("M2: ", m_data._bbll[2]);
    // cv::imshow("M3", m_data._bbll[3]);
    cv::imshow("M2: ", m_data._rbll[2]);
    cv::imshow("M3", m_data._rbll[3]);
    // cv::imshow("R0: ", m_data._rbt[0]);
    // cv::imshow("R3", m_data._rbt[3]);
    // cv::imshow("Output", m_data._dst);
    // cv::imshow("Robot", m_data._rbt);  
  }

  template <int n>
  utils::positionset<n> Detection(std::vector<cv::Mat> & msk, cv::Scalar const& lowerb, cv::Scalar const& upperb, int opElem, int morphElem, int morphSize) {
    assert(!m_data._hmy.empty());

    utils::positionset<n> pos; 

    msk.clear();
    msk.resize(4);
 
    auto &hmy = m_data._hmy;
    auto &dst = m_data._dst;

    cv::Size size = {var::OUTPUT_WIDTH, var::OUTPUT_HEIGHT};
 
    for (int i = 0; i < hmy.size(); ++i) {
      if (i < 2) continue;  
      cv::resize(hmy[i], hmy[i], size);
      recon::ColorDetection(hmy[i], msk[i], lowerb, upperb, m_opElem, m_morphElem, m_morphSize);
      recon::CircleDetection<n>(msk[i], dst, pos);
    }

    // utils::positionset ret;
    // utils::ConvertPositionI2W(pos, ret, "Position : ", m_debug);
    return pos; //ret;
  }

private:
  Data m_data;

  int m_iLowH = 135;
  int m_iHighH = 150;
  int m_iLowS = 50;
  int m_iHighS = 255;
  int m_iLowV = 20;
  int m_iHighV = 255;

  int m_opElem = 0;
  int m_morphSize = 4;
  int m_morphElem = 2;

  int m_frameIndex = 0;
  int m_frameDelta = 4;

  int m_gamma_cor = 100;
  int m_bf = 1;

  bool m_debug;

  utils::positionset<B_EPSILON> m_redPositions, m_redFinal; 
  utils::positionset<B_EPSILON> m_bluePositions, m_blueFinal; 
  
  std::list<recon::utils::robotinfo> m_robotPositions; 

  cv::Point2f m_robotLastPos;
};
}; // namespace app
}; // namespace recon
