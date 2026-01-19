#ifndef BASE_VOCABULARY_H_
#define BASE_VOCABULARY_H_

#include <opencv2/core.hpp>
#include <Thirdparty/DBoW2/DBoW2/BowVector.h>
#include <Thirdparty/DBoW2/DBoW2/FeatureVector.h>

namespace ORB_SLAM2 {

class BaseVocabulary {
public:
    BaseVocabulary() = default;
    BaseVocabulary(int k, int L, DBoW2::WeightingType w, DBoW2::ScoringType s);
    virtual ~BaseVocabulary() = default;

    virtual void transform(const std::vector<cv::Mat>& descriptors, DBoW2::BowVector &v,
        DBoW2::FeatureVector &f, int levelsup) const = 0;
    virtual void transform(const std::vector<cv::Mat>& descriptors, DBoW2::BowVector &v) const = 0;
    virtual double score(const DBoW2::BowVector &a, const DBoW2::BowVector &b) const = 0;
    virtual bool loadFromTextFile(const std::string &filename) = 0;
    virtual unsigned int size() const = 0;
    virtual void saveToTextFile(const std::string &filename) const = 0;
    virtual void create(const std::vector<std::vector<cv::Mat> > &training_features) = 0;
    virtual float descriptorDistance(const cv::Mat& a, const cv::Mat& b) const = 0;
};

}  // namespace ORB_SLAM2

#endif  // BASE_VOCABULARY_H_
