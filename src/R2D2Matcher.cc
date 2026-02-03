#include "R2D2Matcher.h"

namespace ORB_SLAM2 {

R2D2Matcher::R2D2Matcher(const BaseVocabulary *pVoc, float mnRatio)
: KPMatcher(pVoc, mnRatio, false) {

}

float R2D2Matcher::getThLow() const {
    return TH_LOW;
}

float R2D2Matcher::getThHigh() const {
    return TH_HIGH;
}

}  // namespace ORB_SLAM2
