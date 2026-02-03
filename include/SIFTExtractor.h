#ifndef SIFT_EXTRACTOR_H_
#define SIFT_EXTRACTOR_H_

#include "KeypointExtractor.h"

namespace ORB_SLAM2 {

struct SIFTParameters : public ExtractorParameters{
};

class SIFTExtractor : public KeypointExtractor {
public:
    SIFTExtractor(const SIFTParameters *pParams);
    virtual ~SIFTExtractor() = default;

    virtual void operator()(cv::InputArray img, cv::InputArray imgColor,
        std::vector<cv::KeyPoint>& keypoints, cv::OutputArray desc) override;
};

}

#endif  // SIFT_EXTRACTOR_H_
