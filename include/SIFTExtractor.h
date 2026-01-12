#ifndef SIFT_EXTRACTOR_H_
#define SIFT_EXTRACTOR_H_

#include "KeypointExtractor.h"

namespace ORB_SLAM2 {

class SIFTExtractor : public KeypointExtractor {
public:
    SIFTExtractor(int nfeatures);
    virtual ~SIFTExtractor() = default;

    virtual void operator()(cv::InputArray img,
        std::vector<cv::KeyPoint>& keypoints, cv::OutputArray desc) override;
};

}

#endif  // SIFT_EXTRACTOR_H_
