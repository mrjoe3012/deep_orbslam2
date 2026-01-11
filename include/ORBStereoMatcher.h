#ifndef ORB_STEREO_MATCHER_H_
#define ORB_STEREO_MATCHER_H_

#include <vector>
#include <opencv2/core/core.hpp>
#include "StereoMatcher.h"

namespace ORB_SLAM2 {

class ORBextractor;

class ORBStereoMatcher : public StereoMatcher {
public:
    ORBStereoMatcher(const ORBextractor *pExtLeft, const ORBextractor *pExtRight);
    virtual ~ORBStereoMatcher() = default;

    virtual void ComputeStereoMatches(const std::vector<cv::KeyPoint>& kpLeft,
        const std::vector<cv::KeyPoint>& kpRight, const cv::Mat& descLeft,
        const cv::Mat& descRight, const std::vector<float> &scaleFactors,
        const std::vector<float> &invScaleFactors, float mb, float mbf,
        std::vector<float> &vuRight,
        std::vector<float> &vDepth) const override;

private:
    const ORBextractor *mpExtractorLeft = 0;
    const ORBextractor *mpExtractorRight = 0;
};

}  // namespace ORB_SLAM2

#endif  // ORB_STEREO_MATCHER_H_
