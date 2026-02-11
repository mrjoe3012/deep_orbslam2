#include "Factory.h"
#include "ORBStereoMatcher.h"
#include "CVStereoMatcher.h"
#include "Vocabulary.h"
#include "ORBVocabulary.h"
#include "FReal.h"
#include <algorithm>
#include "SIFTMatcher.h"
#include "ORBMatcher.h"
#include "SiLKMatcher.h"
#include "SuperpointMatcher.h"
#include "R2D2Matcher.h"

namespace ORB_SLAM2 {

NNExtractor *Factory::pNNExtractor = nullptr;

KeypointExtractor* Factory::createExtractor(const std::string& name,
const ORBParameters* pOrbParams, const CVParameters* pCvParams,
const NNExtractorParameters *pParams) {
    assertValidAlgorithm(name);
    if (name == "ORB") {
        return new ORBextractor(pOrbParams);
    } else if (name == "ORB_CV") {
        return new CVExtractor(pCvParams, CVExtractor::Algorithm::ORB);
    }else if (name == "SIFT") {
        return new CVExtractor(pCvParams, CVExtractor::Algorithm::SIFT);
    } else if (name == "SiLK" || name == "Superpoint" || name == "R2D2") {
        if (!pNNExtractor) {
            pNNExtractor = new NNExtractor(pParams, name);
        }
        return pNNExtractor;
    } else {
        throw std::runtime_error("Factory missing implementation for extractor: " + name);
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
    } else if (name == "ORB_CV") {
        return new CVStereoMatcher(cv::NormTypes::NORM_HAMMING);
    } else {
        return new CVStereoMatcher(cv::NormTypes::NORM_L2);
    }
}

BaseVocabulary* Factory::createVocabulary(const std::string& name) {
    static constexpr int siftDescLen = 128;
    static constexpr int silkDescLen = 128;
    static constexpr int superpointDescLen = 256;
    static constexpr int r2d2DescLen = 128;
    using SIFTVocabulary = DBoW2::TemplatedVocabulary<
        FReal<siftDescLen>::TDescriptor,
        FReal<siftDescLen>
    >;
    using SiLKVocabulary = DBoW2::TemplatedVocabulary<
        FReal<silkDescLen>::TDescriptor,
        FReal<silkDescLen>
    >;
    using SuperpointVocabulary = DBoW2::TemplatedVocabulary<
        FReal<superpointDescLen>::TDescriptor,
        FReal<superpointDescLen>
    >;
    using R2D2Vocabulary = DBoW2::TemplatedVocabulary<
        FReal<r2d2DescLen>::TDescriptor,
        FReal<r2d2DescLen>
    >;
    assertValidAlgorithm(name);
    if (name == "ORB" || name == "ORB_CV") {
        return new Vocabulary<ORBVocabulary, DBoW2::FORB>();
    } else if (name == "SIFT") {
        return new Vocabulary<SIFTVocabulary, FReal<siftDescLen>>();
    } else if (name == "SiLK") {
        return new Vocabulary<SiLKVocabulary, FReal<silkDescLen>>();
    } else if (name == "Superpoint") {
        return new Vocabulary<SuperpointVocabulary, FReal<superpointDescLen>>();
    } else if (name == "R2D2") {
        return new Vocabulary<R2D2Vocabulary, FReal<r2d2DescLen>>();
    } else {
        throw std::runtime_error("Factory missing implementation for extractor!");
    }
}

BaseVocabulary* Factory::createVocabulary(const std::string& name, int k, int L,
DBoW2::WeightingType weighting, DBoW2::ScoringType scoring) {
    static constexpr int siftDescLen = 128;
    static constexpr int silkDescLen = 128;
    static constexpr int superpointDescLen = 256;
    static constexpr int r2d2DescLen = 128;
    using SIFTVocabulary = DBoW2::TemplatedVocabulary<
        FReal<siftDescLen>::TDescriptor,
        FReal<siftDescLen>
    >;
    using SiLKVocabulary = DBoW2::TemplatedVocabulary<
        FReal<silkDescLen>::TDescriptor,
        FReal<silkDescLen>
    >;
    using SuperpointVocabulary = DBoW2::TemplatedVocabulary<
        FReal<superpointDescLen>::TDescriptor,
        FReal<superpointDescLen>
    >;
    using R2D2Vocabulary = DBoW2::TemplatedVocabulary<
        FReal<r2d2DescLen>::TDescriptor,
        FReal<r2d2DescLen>
    >;
    assertValidAlgorithm(name);
    if (name == "ORB" || name == "ORB_CV") {
        return new Vocabulary<ORBVocabulary, DBoW2::FORB>(k, L, weighting, scoring);
    } else if (name == "SIFT") {
        return new Vocabulary<SIFTVocabulary, FReal<siftDescLen>>(k, L, weighting, scoring);
    } else if (name == "SiLK") {
        return new Vocabulary<SiLKVocabulary, FReal<silkDescLen>>(k, L, weighting, scoring);
    } else if (name == "Superpoint") {
        return new Vocabulary<SuperpointVocabulary, FReal<superpointDescLen>>(k, L, weighting, scoring);
    } else if (name == "R2D2") {
        return new Vocabulary<R2D2Vocabulary, FReal<r2d2DescLen>>(k, L, weighting, scoring);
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
    } else if(name == "ORB_CV") {
        return new ORBMatcher(pVoc, mnratio, false);
    } else if (name == "SIFT") {
        return new SIFTMatcher(pVoc, mnratio);
    } else if (name == "SiLK") {
        return new SiLKMatcher(pVoc, mnratio);
    } else if (name == "Superpoint") {
        return new SuperpointMatcher(pVoc, mnratio);
    } else if (name == "R2D2") {
        return new R2D2Matcher(pVoc, mnratio);
    } else {
        throw std::runtime_error("Unknown algorithm name provided. Got '" + name + "'");
    }
}

void Factory::shutdown() {
    delete pNNExtractor;
    pNNExtractor = nullptr;
}

}  // namespace ORB_SLAM2
