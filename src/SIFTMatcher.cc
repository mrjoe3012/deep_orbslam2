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

int SIFTMatcher::getHistoLen() const {
    return 30;
    // TODO: re-enable this mayve?
    // throw std::runtime_error("getHistoLen() not implemented for SIFT matcher");
}

}  // namespace ORB_SLAM2
