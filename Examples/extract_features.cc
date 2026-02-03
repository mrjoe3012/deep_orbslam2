#include <iostream>
#include <ORBextractor.h>
#include <string>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <cstdio>
#include "NNExtractor.h"
#include "Factory.h"

int main(int argc, char **argv) {
    if (argc != 3) {
        std::printf("Usage: %s <extractor=ORB|SIFT|Superpoint|R2D2|SiLK> <path to image>\n", argv[0]);
        return 1;
    }
    std::string algorithm = argv[1];
    std::printf("Using '%s' extractor.\n", algorithm.c_str());
    std::string imagePath = argv[2];
    std::printf("Reading image from '%s'.\n", imagePath.c_str());
    cv::Mat img = cv::imread(imagePath, cv::IMREAD_COLOR);
    cv::Mat imgGray;
    cv::cvtColor(img, imgGray, cv::COLOR_BGR2GRAY);
    if (img.empty()) {
        std::cout << "Unable to read image!" << std::endl;
        return 2;
    }
    std::cout << "Extracting features..." << std::endl;
    ORB_SLAM2::ORBParameters orbParams;
    ORB_SLAM2::SIFTParameters siftParams;
    ORB_SLAM2::NNExtractorParameters nnParams;

    orbParams.nFeatures = siftParams.nFeatures = nnParams.nFeatures = 2000;
    orbParams.scaleFactor = 1.2f;
    orbParams.nLevels = 8;
    orbParams.iniThFAST = 12;
    orbParams.minThFAST = 7;

    nnParams.pythonPath = "/source/nn_detectors/.venv/bin/python3";
    nnParams.serverScriptPath = "/source/nn_detectors/main.py";
    nnParams.socketPath = "/tmp/orbslam2_socket";

    ORB_SLAM2::KeypointExtractor *pExtractor = ORB_SLAM2::Factory::createExtractor(
        algorithm, &orbParams, &siftParams, &nnParams
    );

    cv::Mat descriptors;
    std::vector<cv::KeyPoint> keypoints;
    (*pExtractor)(imgGray, img, keypoints, descriptors);
    std::cout << "Extracted " << keypoints.size() << " keypoints." << std::endl;
    // draw keypoints on the image 
    for (size_t i = 0; i < keypoints.size(); i++) {
        const cv::KeyPoint& kp = keypoints[i];
        cv::circle(
            img, kp.pt, 5, cv::Scalar(1.0, 0.0, 0.0, 1.0), 2
        );
    }
    cv::imshow("Keypoints", img);
    cv::waitKey(0);
    cv::destroyAllWindows();

    ORB_SLAM2::Factory::shutdown();
    return 0;
}
