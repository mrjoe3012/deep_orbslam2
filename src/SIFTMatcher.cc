#include "SIFTMatcher.h"

namespace ORB_SLAM2 {

SIFTMatcher::SIFTMatcher(const BaseVocabulary *pVoc, float mnRatio)
: KPMatcher(pVoc, mnRatio, false) {

}

float SIFTMatcher::getThLow() const {
    return TH_LOW;
}

float SIFTMatcher::getThHigh() const {
    return TH_HIGH;
}

}  // namespace ORB_SLAM2
