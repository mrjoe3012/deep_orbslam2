#ifndef STEREO_MATCHER_H_
#define STEREO_MATCHER_H_

#include <vector>
#include <opencv2/core.hpp>

namespace ORB_SLAM2 {

class StereoMatcher {
public:
    StereoMatcher() = default;
    virtual ~StereoMatcher() = default;

    virtual void ComputeStereoMatches(const std::vector<cv::KeyPoint>& kpLeft,
            const std::vector<cv::KeyPoint>& kpRight, const cv::Mat& descLeft,
            const cv::Mat& descRight, const std::vector<float> &scaleFactors,
            const std::vector<float> &invScaleFactors, float mb, float mbf,
            std::vector<float> &vuRight,
            std::vector<float> &vDepth) const = 0;
    
protected:
    void OutlierRejection(std::vector<std::pair<float, int>>& vDistIdx,
        std::vector<float>& vuRight, std::vector<float>& vDepth) const;
};

}  // namespace ORB_SLAM2

#endif  // STEREO_MATCHER_H_
