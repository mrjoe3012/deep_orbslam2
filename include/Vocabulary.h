#ifndef VOCABULARY_H_
#define VOCABULARY_H_

#include "BaseVocabulary.h"

namespace ORB_SLAM2 {

template <typename T, typename DescriptorFClass>
class Vocabulary : public BaseVocabulary {
public:
    Vocabulary() {
        this->pVocab = new T();
    }
    Vocabulary(int k, int L, DBoW2::WeightingType w, DBoW2::ScoringType s) {
        this->pVocab = new T(k, L, w, s);
    }
    virtual ~Vocabulary() {
        delete this->pVocab;
    }

    virtual void transform(const std::vector<cv::Mat>& descriptors, DBoW2::BowVector &v,
    DBoW2::FeatureVector &f, int levelsup) const override {
        pVocab->transform(descriptors, v, f, levelsup);
    }
    virtual void transform(const std::vector<cv::Mat>& descriptors, DBoW2::BowVector &v) const override {
        pVocab->transform(descriptors, v);
    }
    virtual double score(const DBoW2::BowVector &a, const DBoW2::BowVector &b) const override {
        return pVocab->score(a, b);
    }
    virtual bool loadFromTextFile(const std::string &filename) override {
        return pVocab->loadFromTextFile(filename);
    }
    virtual unsigned int size() const override {
        return pVocab->size();
    }
    virtual void saveToTextFile(const std::string &filename) const override {
        pVocab->saveToTextFile(filename);
    }
    virtual void create(const std::vector<std::vector<cv::Mat> > &training_features) override {
        pVocab->create(training_features);
    }
    virtual float descriptorDistance(const cv::Mat& a, const cv::Mat& b) const override {
        return DescriptorFClass::distance(a, b);
    }
private:
    T *pVocab;
};

}  // namespace ORB_SLAM2

#endif  // VOCABULARY_H_