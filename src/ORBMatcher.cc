#include "ORBMatcher.h"

namespace ORB_SLAM2 {

const int ORBMatcher::TH_HIGH = 100;
const int ORBMatcher::TH_LOW = 50;
const int ORBMatcher::HISTO_LENGTH = 30;


ORBMatcher::ORBMatcher(const BaseVocabulary *pVocab, float mnratio, bool checkOri)
: KPMatcher(pVocab, mnratio, checkOri) {

}

float ORBMatcher::getThHigh() const {
    return static_cast<float>(TH_HIGH);
}

float ORBMatcher::getThLow() const {
    return static_cast<float>(TH_LOW);
}

int ORBMatcher::getHistoLen() const {
    return HISTO_LENGTH;
}

}  // namespace ORB_SLAM2
