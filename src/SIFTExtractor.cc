#include "SIFTExtractor.h"

#include <opencv2/core/core.hpp>
#include <opencv2/features2d.hpp>

namespace ORB_SLAM2 {

SIFTExtractor::SIFTExtractor(const SIFTParameters *pParams)
: KeypointExtractor(pParams) {

}

void SIFTExtractor::operator()(cv::InputArray img, cv::InputArray imgColor, std::vector<cv::KeyPoint>& keypoints,
cv::OutputArray descriptors) {
    (void)imgColor;
    keypoints.clear();
    mvImagePyramid.clear();
    mvImagePyramid.push_back(img.getMat());
    cv::Ptr<cv::SIFT> pSift = cv::SIFT::create(nfeatures);
    cv::Mat descMat;
    pSift->detectAndCompute(img, cv::Mat(), keypoints, descMat);
    // octave is used by the rest of the code under the assumptions keypoints
    // come from ORB image pyramid, which they don't.
    for (auto& kp : keypoints) {
        kp.octave = 0;
    }
    descMat.copyTo(descriptors);
}

}  // namespace ORB_SLAM2
