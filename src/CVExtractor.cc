#include <CVExtractor.h>

#include <opencv2/core/core.hpp>
#include <opencv2/features2d.hpp>
#include "QuadtreeKeypointFilter.h"
#include <iostream>

#include <ORBextractor.h>
namespace ORB_SLAM2 {

CVExtractor::CVExtractor(const CVParameters *pParams, Algorithm alg)
: KeypointExtractor(pParams), algorithm(alg) {

}

void CVExtractor::operator()(cv::InputArray img, cv::InputArray imgColor, std::vector<cv::KeyPoint>& keypoints,
cv::OutputArray descriptors) {
    (void)imgColor;
    keypoints.clear();
    mvImagePyramid.clear();
    mvImagePyramid.push_back(img.getMat());
    size_t descSizeInBytes =
        algorithm == SIFT ?
        128 * sizeof(float) 
        :
        32 * sizeof(char);
    cv::Mat descMat;
    switch (algorithm) {
        case(SIFT): {
            cv::Ptr<cv::Feature2D> pExtractor =
                    cv::Ptr<cv::Feature2D>(cv::SIFT::create(10000, 5, 0.01, 5, 1.6));
            pExtractor->detectAndCompute(img, cv::Mat(), keypoints, descMat); 
            break;
        }
        case (ORB): {
            cv::Ptr<cv::ORB> pOrb = cv::Ptr<cv::ORB>(cv::ORB::create(50000));
            pOrb->setFastThreshold(12);
            pOrb->detectAndCompute(img, cv::Mat(), keypoints, descMat);
            break;
        }
        default: {
            throw std::runtime_error("Unimplemented algorithm!");
            break;
        }
    }
    QuadtreeKeypointFilter quadtree(nfeatures);
    auto indices = quadtree.filter(keypoints, static_cast<size_t>(img.cols()), static_cast<size_t>(img.rows()));
    size_t i = 0;
    descriptors.create(indices.size(), descMat.cols, descMat.type());
    while (!indices.empty()) {
        std::pop_heap(indices.begin(), indices.end(), std::greater<size_t>());
        size_t idx = indices.back();
        indices.pop_back();
        keypoints[i] = keypoints[idx];
        std::memcpy(
            descriptors.getMat().row(i).ptr<uint8_t>(),
            descMat.row(idx).ptr<uint8_t>(),
            descSizeInBytes
        );
        i++;
    }
    keypoints.resize(i);
    // octave is used by the rest of the code under the assumptions keypoints
    // come from custom ORB image pyramid, which they don't.
    for (auto& kp : keypoints) {
        kp.octave = 0;
    }
}

}  // namespace ORB_SLAM2
