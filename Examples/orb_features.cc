#include <iostream>
#include <ORBextractor.h>
#include <string>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

int main(int argc, char **argv) {
    if (argc != 2) {
        std::cout << "Usage: orb_features <path to image>" << std::endl;
        return 1;
    }
    std::string imagePath = argv[1];
    std::cout << "Reading image from \"" << imagePath << "\"" << std::endl;
    cv::Mat img = cv::imread(imagePath, cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
        std::cout << "Unable to read image!" << std::endl;
        return 2;
    }
    std::cout << "Extracting features..." << std::endl;
    ORB_SLAM2::ORBextractor extractor(
        2000, 1.2,
        8, 20, 7
    );
    cv::Mat mask, descriptors;
    std::vector<cv::KeyPoint> keypoints;
    extractor(
        img, mask, keypoints, descriptors
    );
    std::cout << "Extracted " << keypoints.size() << " keypoints." << std::endl;
    // draw keypoints on the image 
    for (size_t i = 0; i < keypoints.size() && i < 100; i++) {
        const cv::KeyPoint& kp = keypoints[i];
        cv::circle(
            img, kp.pt, 5, cv::Scalar(1.0, 0.0, 0.0, 1.0), 2
        );
    }
    cv::imshow("Keypoints", img);
    cv::waitKey(0);
    cv::destroyAllWindows();
    return 0;
}
