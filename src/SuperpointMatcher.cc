#include "SuperpointMatcher.h"

namespace ORB_SLAM2 {

SuperpointMatcher::SuperpointMatcher(const BaseVocabulary *pVoc, float mnRatio)
: KPMatcher(pVoc, mnRatio, false) {

}

float SuperpointMatcher::getThLow() const {
    return TH_LOW;
}

float SuperpointMatcher::getThHigh() const {
    return TH_HIGH;
}

}  // namespace ORB_SLAM2
