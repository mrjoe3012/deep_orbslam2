#include <iostream>
#include <cstdio>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "ORBextractor.h"
#include "SIFTExtractor.h"
#include "Factory.h"
#include "BaseVocabulary.h"
#include "FReal.h"

void printUsage(char **argv) {
    std::printf("Usage: %s <extractor=ORB|SIFT|Superpoint|R2D2|SiLK> <images>\n", argv[0]);
}

int main(int argc, char **argv) {

    if (argc <= 3) {
        printUsage(argv);
        return 1;
    }

    std::string extractorName = argv[1];

    ORB_SLAM2::SIFTParameters siftParams;
    ORB_SLAM2::ORBParameters orbParams;

    orbParams.nFeatures = siftParams.nFeatures = 20;
    orbParams.scaleFactor = 1.2f;
    orbParams.nLevels = 8;
    orbParams.iniThFAST = 12;
    orbParams.minThFAST = 7;

    ORB_SLAM2::KeypointExtractor *pExtractor = ORB_SLAM2::Factory::createExtractor(
        extractorName, &orbParams, &siftParams
    );

    const int nImages = argc - 2;
    std::vector<std::vector<cv::Mat>> features;
    std::vector<cv::KeyPoint> imgKp;
    cv::Mat imgDesc;
    features.reserve(nImages);

    std::printf("Computing features...\n");
    size_t nDescriptors = 0;

    for (int i = 2; i < argc; i++) {
        std::string path = argv[i];
        cv::Mat imgGray = cv::imread(path, cv::IMREAD_GRAYSCALE);
        if (imgGray.empty()) {
            std::printf("Unable to read image '%s'\n", path.c_str());
            continue;
        }
        (*pExtractor)(imgGray, imgKp, imgDesc);
        if (imgKp.size() == 0) {
            std::printf("No keypoints found in image '%s'\n", path.c_str());
            continue;
        }
        features.push_back(std::vector<cv::Mat>());
        features.back().resize(imgDesc.rows);
        for (size_t i = 0; i < imgDesc.rows; i++) {
            imgDesc.row(i).copyTo(features.back()[i]);
        }
        nDescriptors += imgDesc.rows;
    }

    std::printf("Finished extracting features.\n");

    const DBoW2::WeightingType weighting = DBoW2::WeightingType::TF_IDF;
    const DBoW2::ScoringType scoring = DBoW2::ScoringType::L2_NORM;
    const int k = 10;
    const int L = 6;

    ORB_SLAM2::BaseVocabulary *pVocabulary = ORB_SLAM2::Factory::createVocabulary(extractorName,
        k, L, weighting, scoring); 
    std::string outputPath = extractorName + "VOC.txt";
    std::printf("Training vocabulary with %zu descriptors...\n", nDescriptors);
    pVocabulary->create(features);
    std::printf("Finished training vocabulary. Saving vocabulary to '%s'\n", outputPath.c_str());
    pVocabulary->saveToTextFile(outputPath);

    // for each image, print the closest matches
    std::vector<float> scores;
    std::vector<int> indices;
    scores.resize(features.size());
    indices.resize(features.size());
    static const int nMatches = 5;
    for (size_t i = 0; i < std::min(static_cast<size_t>(10), features.size()); i++) {
        DBoW2::BowVector iBow, jBow;
        pVocabulary->transform(features[i], iBow);
        for (size_t j = 0; j < features.size(); j++) {
            indices[j] = j;
            pVocabulary->transform(features[j], jBow);
            scores[j] = pVocabulary->score(iBow, jBow);
        }
        std::sort(indices.begin(), indices.end(), [&scores](int i, int j) {
            return scores[i] > scores[j];
        });
        std::printf("------------------------------------\n");
        std::printf("Top %d matches for image idx %d\n", nMatches, i);
        for (size_t k = 0; k < nMatches; k++) {
            std::printf("\timage %d (score = %f)\n", indices[k], scores[indices[k]]);
        }
    }

    return 0;
}
