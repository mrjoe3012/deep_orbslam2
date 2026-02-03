#ifndef KEYPOINT_EXTRACTOR_H_
#define KEYPOINT_EXTRACTOR_H_

#include <opencv2/core/core.hpp>

namespace ORB_SLAM2 {

struct ExtractorParameters {
    virtual ~ExtractorParameters() = default;
    int nFeatures;
};

class KeypointExtractor {
public:
    KeypointExtractor(const ExtractorParameters *pParams);
    virtual ~KeypointExtractor() = default;
    virtual void operator()(cv::InputArray imageGray, cv::InputArray imageColor,
        std::vector<cv::KeyPoint>& keypoints, cv::OutputArray descriptors) = 0;
        
    virtual inline int GetLevels() {
        return 1;
    }

    virtual inline float GetScaleFactor() {
        return 1.2;
    }

    virtual inline std::vector<float> GetScaleFactors() {
        return {1.0};
    }

    virtual inline std::vector<float> GetInverseScaleFactors() {
        return {1.0};
    }

    virtual inline std::vector<float> GetScaleSigmaSquares() {
        return {1.0};
    }

    virtual inline std::vector<float> GetInverseScaleSigmaSquares() {
        return {1.0};
    }

    // operator() must put at least one image in this, even if an image
    // pyramid isn't used.
    std::vector<cv::Mat> mvImagePyramid;

protected:
    int nfeatures;
};

}  // namespace ORB_SLAM2

#endif  // KEYPOINT_EXTRACTOR_H_
