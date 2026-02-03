#ifndef R2D2_MATCHER_H_
#define R2D2_MATCHER_H_

#include "KPMatcher.h"

namespace ORB_SLAM2 {

class R2D2Matcher : public KPMatcher {
public:
    R2D2Matcher(const BaseVocabulary *pVocab, float mnratio = 0.6f);
    virtual ~R2D2Matcher() = default;

    static constexpr float TH_LOW = 0.35 * 0.35;
    static constexpr float TH_HIGH = 0.75 * 0.75;

    virtual float getThLow() const override;
    virtual float getThHigh() const override;
};

}  // namespace ORB_SLAM2

#endif  // R2D2_MATCHER_H_