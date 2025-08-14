#include "app.hpp"
#include "homography.hpp"

#include <cstdio>

// #define DEBUG;

int main(int argc, char **argv) {
  Viewer *app = new recon::app::ReconViewer(true);
#ifdef DEBUG
  app = new app::CapReconApp("../captures/combined-0001.mkv", Mode::RECON);
#else
  if (argc == 1) {
    std::cerr << "Usage: " << argv[0]
              << " [image|capture] <data>"
              << std::endl;
    return EXIT_FAILURE;
  }

  std::string input;
  bool capture = false;
  if (argc > 1) {
    std::string arg = argv[1];
    if (arg.compare("image") == 0) {
      input = argc > 2 ? argv[2] : "../images/combined1.png";
    } else if (arg.compare("capture") == 0) {
      capture = true;
      input = argc > 2 ? argv[2] : "../captures/combined-0001.mkv";
    } else {
      std::cerr << "Invalid mode argument '" << argv[1]
                << "': retry with "
                   "[image|capture]";
      return EXIT_FAILURE;
    }
  }
#endif
  cv::VideoCapture* cap;
  cv::Mat img;
  int frameCount = 0;
  int frameIndex = 0;
  if (capture) {
    cap = new cv::VideoCapture(input);
    if (!cap->isOpened()) {
      std::cerr << "Invalid input '" << input << "' : Capture unevailable \n"
                  << std::endl;
      exit(1);
    }
    frameCount = int(cap->get(cv::CAP_PROP_FRAME_COUNT));
  } else {
    img = cv::imread(input);
    if (!img.data) {
      std::cerr << "Invalid input '" << input << "' : No image data \n"
                << std::endl;
      exit(1);
    }
  }

  app->Control();
  while (1) {
    if (capture) {
      if (frameIndex == frameCount - 1) {
        cap->set(cv::CAP_PROP_POS_FRAMES, 0);
      }

      bool bSuccess = cap->read(img);
      assert(bSuccess);

      frameIndex = (frameIndex + 1) % frameCount;
    } 
    app->Process(img);

    if (cv::waitKey(30) == 27) {
      std::cout << "Exit" << std::endl;
      break;
    }
  }

  if (capture) delete cap;

  delete app;
  return EXIT_SUCCESS;
}
