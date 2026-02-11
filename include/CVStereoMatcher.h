#ifndef CV_STEREO_MATHCER_H_
#define CV_STEREO_MATCHER_H_

#include "StereoMatcher.h"

namespace ORB_SLAM2 {

class CVStereoMatcher : public StereoMatcher {
public:
    CVStereoMatcher(cv::NormTypes normType);
    virtual ~CVStereoMatcher() = default;

    virtual void ComputeStereoMatches(const std::vector<cv::KeyPoint>& kpLeft,
            const std::vector<cv::KeyPoint>& kpRight, const cv::Mat& descLeft,
            const cv::Mat& descRight, const std::vector<float> &scaleFactors,
            const std::vector<float> &invScaleFactors, float mb, float mbf,
            std::vector<float> &vuRight,
            std::vector<float> &vDepth) const override;
private:
    cv::NormTypes normType;
};

}  // namespace ORB_SLAM2

#endif  // CV_STEREO_MATCHER_H_
