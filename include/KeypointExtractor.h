#ifndef KEYPOINT_EXTRACTOR_H_
#define KEYPOINT_EXTRACTOR_H_

#include <opencv2/core/core.hpp>

namespace ORB_SLAM2 {

class KeypointExtractor {
public:
    KeypointExtractor(int nfeatures);
    virtual ~KeypointExtractor() = default;
    virtual void operator()(cv::InputArray image, std::vector<cv::KeyPoint>& keypoints,
        cv::OutputArray descriptors) = 0;

protected:
    int nfeatures;
};

}  // namespace ORB_SLAM2

#endif  // KEYPOINT_EXTRACTOR_H_
