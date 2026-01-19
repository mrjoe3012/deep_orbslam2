#include "Factory.h"
#include "ORBStereoMatcher.h"
#include "CVStereoMatcher.h"
#include "Vocabulary.h"
#include "ORBVocabulary.h"
#include "FReal.h"
#include <algorithm>
#include "SIFTMatcher.h"
#include "ORBMatcher.h"

namespace ORB_SLAM2 {

KeypointExtractor* Factory::createExtractor(const std::string& name,
const ORBParameters* pOrbParams, const SIFTParameters* pSiftParams) {
    assertValidAlgorithm(name);
    if (name == "ORB") {
        return new ORBextractor(pOrbParams);
    } else if (name == "SIFT") {
        return new SIFTExtractor(pSiftParams);
    } else {
        throw std::runtime_error("Factory missing implementation for extractor!");
    }
}

StereoMatcher* Factory::createStereoMatcher(const std::string& name,
const KeypointExtractor *pExtLeft, const KeypointExtractor *pExtRight) {
    assertValidAlgorithm(name);
    if (name == "ORB") {
        return new ORBStereoMatcher(
            dynamic_cast<const ORBextractor*>(pExtLeft),
            dynamic_cast<const ORBextractor*>(pExtRight)
        );
    } else {
        return new CVStereoMatcher();
    }
}

BaseVocabulary* Factory::createVocabulary(const std::string& name) {
    static constexpr int siftDescLen = 128;
    using SIFTVocabulary = DBoW2::TemplatedVocabulary<
        FReal<siftDescLen>::TDescriptor,
        FReal<siftDescLen>
    >;
    assertValidAlgorithm(name);
    if (name == "ORB") {
        return new Vocabulary<ORBVocabulary, DBoW2::FORB>();
    } else if (name == "SIFT") {
        return new Vocabulary<SIFTVocabulary, FReal<siftDescLen>>();
    } else {
        throw std::runtime_error("Factory missing implementation for extractor!");
    }
}

BaseVocabulary* Factory::createVocabulary(const std::string& name, int k, int L,
DBoW2::WeightingType weighting, DBoW2::ScoringType scoring) {
    static constexpr int siftDescLen = 128;
    using SIFTVocabulary = DBoW2::TemplatedVocabulary<
        FReal<siftDescLen>::TDescriptor,
        FReal<siftDescLen>
    >;
    assertValidAlgorithm(name);
    if (name == "ORB") {
        return new Vocabulary<ORBVocabulary, DBoW2::FORB>(k, L, weighting, scoring);
    } else if (name == "SIFT") {
        return new Vocabulary<SIFTVocabulary, FReal<siftDescLen>>(k, L, weighting, scoring);
    } else {
        throw std::runtime_error("Factory missing implementation for extractor!");
    }
}

void Factory::assertValidAlgorithm(const std::string &name) {
    if (std::find(names().begin(), names().end(), name) == names().end()) {
        throw std::runtime_error("Unknown algorithm name provided. Got '" + name + "'");
    }
}

KPMatcher* Factory::createMatcher(const std::string& name, const BaseVocabulary *pVoc,
float mnratio, bool checkRot) {
    assertValidAlgorithm(name);
    if (name == "ORB") {
        return new ORBMatcher(pVoc, mnratio, checkRot);
    } else if (name == "SIFT") {
        return new SIFTMatcher(pVoc, mnratio);
    } else {
        throw std::runtime_error("Unknown algorithm name provided. Got '" + name + "'");
    }
}

}  // namespace ORB_SLAM2
