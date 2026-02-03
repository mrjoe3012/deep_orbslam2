#ifndef SiLK_MATCHER_H_
#define SiLK_MATCHER_H_

#include "KPMatcher.h"

namespace ORB_SLAM2 {

class SiLKMatcher : public KPMatcher {
public:
    SiLKMatcher(const BaseVocabulary *pVocab, float mnratio = 0.6f);
    virtual ~SiLKMatcher() = default;

    static constexpr float TH_LOW = 0.8 * 0.8;
    static constexpr float TH_HIGH = 1.6 * 1.6;

    virtual float getThLow() const override;
    virtual float getThHigh() const override;
};

}  // namespace ORB_SLAM2

#endif  // SiLK_MATCHER_H_