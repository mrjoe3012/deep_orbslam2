#ifndef SIFT_EXTRACTOR_H_
#define SIFT_EXTRACTOR_H_

#include "KeypointExtractor.h"

namespace ORB_SLAM2 {

struct CVParameters : public ExtractorParameters{
};

/**
 * @brief Keypoint extraction for ORB and SIFT Using OpenCV
 * 
 */
class CVExtractor : public KeypointExtractor {
public:
    enum Algorithm {
        ORB = 0,
        SIFT
    };

    CVExtractor(const CVParameters *pParams, Algorithm alg);
    virtual ~CVExtractor() = default;

    virtual void operator()(cv::InputArray img, cv::InputArray imgColor,
        std::vector<cv::KeyPoint>& keypoints, cv::OutputArray desc) override;

private:
    Algorithm algorithm;
};

}

#endif  // SIFT_EXTRACTOR_H_
