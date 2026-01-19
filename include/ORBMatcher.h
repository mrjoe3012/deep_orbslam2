#ifndef ORB_MATCHER_H_
#define ORB_MATCHER_H_

#include "KPMatcher.h"

namespace ORB_SLAM2 {

class ORBMatcher : public KPMatcher {
public:
    ORBMatcher(const BaseVocabulary *pVocab, float mnratio=0.6, bool checkOri=true);
    virtual ~ORBMatcher() = default;

    virtual float getThLow() const override;
    virtual float getThHigh() const override;
    virtual int getHistoLen() const override;

    static const int TH_LOW;
    static const int TH_HIGH;
    static const int HISTO_LENGTH;
};

}  // namespace ORB_SLAM2

#endif  // ORB_MATCHER_H_
