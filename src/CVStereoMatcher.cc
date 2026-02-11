#include "CVStereoMatcher.h"

#include "opencv2/features2d.hpp"

namespace ORB_SLAM2 {

CVStereoMatcher::CVStereoMatcher(cv::NormTypes normType) : normType(normType) {

}

void CVStereoMatcher::ComputeStereoMatches(const std::vector<cv::KeyPoint>& kpLeft,
const std::vector<cv::KeyPoint>& kpRight, const cv::Mat& descLeft,
const cv::Mat& descRight, const std::vector<float> &scaleFactors,
const std::vector<float> &invScaleFactors, float mb, float mbf,
std::vector<float> &vuRight,
std::vector<float> &vDepth) const {
    vDepth = std::vector<float>(kpLeft.size(), -1.0f);
    vuRight = std::vector<float>(kpLeft.size(), -1.0f);

    const float minZ = mb;
    const float minD = 0;
    const float maxD = mbf / minZ;

    cv::Ptr<cv::DescriptorMatcher> pMatcher =
        normType == cv::NormTypes::NORM_L2 ?
            cv::DescriptorMatcher::create("BruteForce") :
            cv::DescriptorMatcher::create("BruteForce-Hamming");
    std::vector<cv::DMatch> matches;
    std::vector<std::pair<float, int>> vDistIdx;
    vDistIdx.reserve(kpLeft.size());
    pMatcher->match(descRight, descLeft, matches);
    for (const auto& match : matches) {
        const float uLeft = kpLeft[match.trainIdx].pt.x;
        const float uRight = kpRight[match.queryIdx].pt.x;
        float disparity = uLeft - uRight;
        if (disparity >= minD && disparity <= maxD) {
            if (disparity <= 0.0f) {
                disparity = 0.01f;
            }
            vDepth[match.trainIdx] = mbf / disparity;
            vuRight[match.trainIdx] = uRight;
            vDistIdx.push_back(std::pair<float, int>(match.distance, match.trainIdx));
        }
    }

    OutlierRejection(vDistIdx, vuRight, vDepth);

}

}  // namespace OBR_SLAM2
