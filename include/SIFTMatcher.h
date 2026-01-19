#ifndef SIFT_MATCHER_H_
#define SIFT_MATCHER_H_

#include "KPMatcher.h"

namespace ORB_SLAM2 {

class SIFTMatcher : public KPMatcher {
public:
    SIFTMatcher(const BaseVocabulary *pVocab, float mnratio = 0.6f);
    virtual ~SIFTMatcher() = default;

    static constexpr float TH_LOW = 100 * 100;  // TODO: fix these
    static constexpr float TH_HIGH = 300 * 300;

    virtual float getThLow() const override;
    virtual float getThHigh() const override;
    virtual int getHistoLen() const override;
};

}  // namespace ORB_SLAM2

#endif  // SIFT_MATCHER_H_