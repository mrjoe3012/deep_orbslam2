#include "SiLKMatcher.h"

namespace ORB_SLAM2 {

SiLKMatcher::SiLKMatcher(const BaseVocabulary *pVoc, float mnRatio)
: KPMatcher(pVoc, mnRatio, false) {

}

float SiLKMatcher::getThLow() const {
    return TH_LOW;
}

float SiLKMatcher::getThHigh() const {
    return TH_HIGH;
}

}  // namespace ORB_SLAM2
