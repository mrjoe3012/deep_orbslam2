#ifndef STEREO_MATCHER_HPP_
#define STEREO_MATCHER_HPP_

#include <vector>
#include <opencv2/core.hpp>

namespace ORB_SLAM2 {

class ORBextractor;

class StereoMatcher {
public:
    StereoMatcher(const ORBextractor *pExtLeft, const ORBextractor *pExtRight);
    ~StereoMatcher() = default;
    StereoMatcher(const StereoMatcher&) = delete;
    StereoMatcher& operator=(const StereoMatcher&) = delete;

    void ComputeStereoMatches(const std::vector<cv::KeyPoint>& kpLeft,
        const std::vector<cv::KeyPoint>& kpRight, const cv::Mat& descLeft,
        const cv::Mat& descRight, float mb, float mbf, const std::vector<float> &scaleFactors,
        const std::vector<float> &invScaleFactors,
        std::vector<float> &vuRight,
        std::vector<float> &vDepth) const;

private:
    const ORBextractor *mpExtractorLeft = 0;
    const ORBextractor *mpExtractorRight = 0;
};

}  // namespace ORB_SLAM2

#endif  // STEREO_MATCHER_HPP_
