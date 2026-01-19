#ifndef FACTORY_H_
#define FACTORY_H_

#include "KeypointExtractor.h"
#include "ORBextractor.h"
#include "SIFTExtractor.h"
#include "Thirdparty/DBoW2/DBoW2/BowVector.h"

namespace ORB_SLAM2 {

class StereoMatcher;
class BaseVocabulary;
class KPMatcher;

class Factory {
public:
    static KeypointExtractor* createExtractor(const std::string &name,
        const ORBParameters *pOrbParams, const SIFTParameters *pSiftParams);
    
    static StereoMatcher* createStereoMatcher(const std::string &extractorName,
        const KeypointExtractor *pLeftExt, const KeypointExtractor *pRightext);

    inline static std::vector<std::string> names() {
        return {
            "ORB",
            "SIFT",
            // "Superpoint",
            // "SiLK",
            // "R2D2",
        };
    }

    static BaseVocabulary* createVocabulary(const std::string &name);
    static BaseVocabulary* createVocabulary(const std::string &name, int k, int L,
        DBoW2::WeightingType weighting, DBoW2::ScoringType scoring);

    static KPMatcher* createMatcher(const std::string& algorithm, const BaseVocabulary *pVoc,
        float mnRatio, bool checkRot);
private:
    Factory();
    static void assertValidAlgorithm(const std::string &name);
};

}  // namespace ORB_SLAM2

#endif  // FACTORY_H_
