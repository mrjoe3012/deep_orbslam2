#ifndef Superpoint_MATCHER_H_
#define Superpoint_MATCHER_H_

#include "KPMatcher.h"

namespace ORB_SLAM2 {

class SuperpointMatcher : public KPMatcher {
public:
    SuperpointMatcher(const BaseVocabulary *pVocab, float mnratio = 0.6f);
    virtual ~SuperpointMatcher() = default;

    static constexpr float TH_LOW = 0.6 * 0.6;
    static constexpr float TH_HIGH = 1.2 * 1.2;

    virtual float getThLow() const override;
    virtual float getThHigh() const override;
};

}  // namespace ORB_SLAM2

#endif  // Superpoint_MATCHER_H_