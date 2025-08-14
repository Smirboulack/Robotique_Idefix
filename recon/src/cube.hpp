#pragma once

#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>

#include "global_vars.hpp"
#include "utils.hpp"

namespace recon {
    
    inline void squareDetection(cv::Mat const &src, cv::Mat &dst) {
        cv::Mat canny_output;
        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        std::vector<std::vector<cv::Point>> squares;

        cv::Canny(src, canny_output, 50, 150, 3);

        cv::findContours(canny_output, contours, hierarchy, cv::RETR_TREE,
                         cv::CHAIN_APPROX_SIMPLE, {0, 0});
        
        std::vector<cv::Point> approx;
        for (size_t i = 0; i < contours.size(); ++i) {
            cv::approxPolyDP(cv::Mat(contours[i]), approx, cv::arcLength(cv::Mat(contours[i]), true)*0.02, true);
            
            if (approx.size() >= 4 && fabs(contourArea(cv::Mat(approx))) > 1 && cv::isContourConvex(cv::Mat(approx))) {
                double maxCosine = 0;

                for( int j = 2; j < 5; j++ )
                {
                    double cosine = fabs(utils::angle(approx[j%4], approx[j-2], approx[j-1]));
                    maxCosine = MAX(maxCosine, cosine);
                }
                std::cout << approx.size() << "  " << fabs(contourArea(cv::Mat(approx))) << "  " << cv::isContourConvex(cv::Mat(approx)) << std::endl;
                std::cout << maxCosine << std::endl;
                if( maxCosine < 0.3) {
                    
                    squares.push_back(approx);
                }
            }
        }
        std::cout << squares.size() << std::endl;
        for (auto & square: squares) {
            cv::Rect rect = boundingRect(cv::Mat(square));
            cv::Point moyenne = (square[0] + square[1] + square[2] + square[3])/4;
            cv::rectangle(dst, rect, cv::Scalar(255, 0, 0));
            cv::circle(dst, moyenne, 2, cv::Scalar(255, 0, 0));
        }      
        // dst = canny_output;
        
    }

};