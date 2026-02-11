#include <CVExtractor.h>

#include <opencv2/core/core.hpp>
#include <opencv2/features2d.hpp>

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
    cv::Ptr<cv::Feature2D> pExtractor =
        algorithm == SIFT ?
            cv::Ptr<cv::Feature2D>(cv::SIFT::create(nfeatures)) :
            cv::Ptr<cv::Feature2D>(cv::ORB::create(nfeatures));
    cv::Mat descMat;
    pExtractor->detectAndCompute(img, cv::Mat(), keypoints, descMat);
    // octave is used by the rest of the code under the assumptions keypoints
    // come from ORB image pyramid, which they don't.
    for (auto& kp : keypoints) {
        kp.octave = 0;
    }
    descMat.copyTo(descriptors);
}

}  // namespace ORB_SLAM2
