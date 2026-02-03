#include <iostream>
#include <cstdio>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <filesystem>
#include <fstream>

#include "ORBextractor.h"
#include "SIFTExtractor.h"
#include "Factory.h"
#include "BaseVocabulary.h"
#include "FReal.h"
#include "NNExtractor.h"

namespace fs = std::filesystem;

void printUsage(char **argv) {
    std::printf("Usage: %s <extractor=ORB|SIFT|Superpoint|R2D2|SiLK> <images or .descriptor file>\n", argv[0]);
}

// compute the descriptors from scratch by loading each image and
// using the extractor
void computeDescriptors(const std::vector<std::string>& imgPaths, ORB_SLAM2::KeypointExtractor *pExtractor,
std::vector<std::vector<cv::Mat>> &descriptors, size_t &nDescriptors);

// load / save pre-computed descriptors from a binary file
// format of file:
// - first 4 bytes, uint32 indicating descriptor length
// - then some number of blocks as follows:
//   - 4 bytes for number of descriptors in the 'bag'
//  - that many descriptor-length blocks of floats
// *** native endian-ness assumed, won't work with failes created from another computer
void loadDescriptors(const std::string& filename, std::vector<std::vector<cv::Mat>>& descirptors, size_t &nDescriptors);
void saveDescriptors(const std::string& filename, const std::vector<std::vector<cv::Mat>>& descriptors);

int main(int argc, char **argv) {

    if (argc < 3) {
        printUsage(argv);
        return 1;
    }

    bool loadingDescriptors = argc == 3;

    std::string extractorName = argv[1];

    ORB_SLAM2::SIFTParameters siftParams;
    ORB_SLAM2::ORBParameters orbParams;
    ORB_SLAM2::NNExtractorParameters nnParams;

    orbParams.nFeatures = siftParams.nFeatures = nnParams.nFeatures = 20;
    orbParams.scaleFactor = 1.2f;
    orbParams.nLevels = 8;
    orbParams.iniThFAST = 12;
    orbParams.minThFAST = 7;

    nnParams.pythonPath = "/source/nn_detectors/.venv/bin/python3";
    nnParams.serverScriptPath = "/source/nn_detectors/main.py";
    nnParams.socketPath = "/tmp/orbslam2_socket";

    size_t nDescriptors = 0;
    std::vector<std::vector<cv::Mat>> features;

    if (loadingDescriptors) {
        std::string descFilePath = argv[2];
        loadDescriptors(descFilePath, features, nDescriptors);
    } else {
        std::printf("Computing features...\n");
        std::vector<std::string> imgPaths;
        imgPaths.reserve(argc);
        // some arguments may be directories
        for (int i = 2; i < argc; i++) {
            std::string pathStr = argv[i];
            fs::path path(pathStr);
            if (fs::is_regular_file(path)) {
                imgPaths.push_back(pathStr);
            } else if (fs::is_directory(path)) {
                for (const auto& entry : fs::directory_iterator(path)) {
                    const fs::path& entryPath = entry.path();
                    if (entryPath.has_extension() && fs::is_regular_file(entryPath)) {
                        imgPaths.push_back(entryPath.string());
                    }
                }
            }
        }
        ORB_SLAM2::KeypointExtractor *pExtractor = ORB_SLAM2::Factory::createExtractor(
            extractorName, &orbParams, &siftParams, &nnParams
        );

        computeDescriptors(imgPaths, pExtractor, features, nDescriptors);
    }

    // for some reason, training bow can result in descriptors changing
    // so clone it for saving purposes
    std::vector<std::vector<cv::Mat>> featureClone;
    featureClone.resize(features.size());
    for (size_t i = 0; i < features.size(); i++) {
        for (const auto& mat : features[i]) {
            featureClone[i].push_back(mat.clone());
        }
    }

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

    std::string descriptorOutPath = extractorName + ".descriptors";
    if (!loadingDescriptors) {
        std::printf("Saving descriptors to '%s'\n", outputPath.c_str());
        saveDescriptors(descriptorOutPath, featureClone);
    }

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
        std::printf("Top %d matches for image idx %zu\n", nMatches, i);
        for (size_t k = 0; k < nMatches; k++) {
            std::printf("\timage %d (score = %f)\n", indices[k], scores[indices[k]]);
        }
    }

    ORB_SLAM2::Factory::shutdown();

    return 0;
}

void computeDescriptors(const std::vector<std::string>& imgPaths, ORB_SLAM2::KeypointExtractor *pExtractor,
std::vector<std::vector<cv::Mat>> &features, size_t &nDescriptors) {
    std::printf("Loading %zu images...\n", imgPaths.size());

    std::vector<cv::KeyPoint> imgKp;
    cv::Mat imgDesc;
    size_t imgLoadingProgress = 0;
    nDescriptors = 0;
    features.clear();
    features.reserve(imgPaths.size());

    for (const auto& path : imgPaths) {
        cv::Mat img = cv::imread(path, cv::IMREAD_COLOR);
        cv::Mat imgGray;
        if (img.empty()) {
            std::printf("Unable to read image '%s'\n", path.c_str());
            continue;
        }
        cv::cvtColor(img, imgGray, cv::COLOR_BGR2GRAY);
        (*pExtractor)(imgGray, img, imgKp, imgDesc);
        if (imgKp.size() == 0) {
            std::printf("No keypoints found in image '%s'\n", path.c_str());
            continue;
        }
        features.push_back(std::vector<cv::Mat>());
        features.back().resize(imgDesc.rows);
        for (int i = 0; i < imgDesc.rows; i++) {
            imgDesc.row(i).copyTo(features.back()[i]);
        }
        nDescriptors += imgDesc.rows;
        imgLoadingProgress += 1;
        if (imgLoadingProgress % 100 == 0) {
            float percentage = 100.0f * static_cast<float>(imgLoadingProgress) / imgPaths.size();
            std::printf("%.2f%%\n", percentage);
        }
    }

    std::printf("Finished extracting features.\n");
}

void loadDescriptors(const std::string& filename, std::vector<std::vector<cv::Mat>>& features, size_t &nDescriptors) {
    std::ifstream file(filename, std::ios::binary | std::ios::in);
    uint32_t descriptorLength;
    file.read(reinterpret_cast<char*>(&descriptorLength), sizeof(uint32_t));
    nDescriptors = 0;
    features.clear();
    while (true) {
        uint32_t bagSize;
        file.read(reinterpret_cast<char*>(&bagSize), sizeof(uint32_t));
        if (file.eof()) {
            break;
        }
        features.push_back(std::vector<cv::Mat>());
        features.back().reserve(bagSize);
        nDescriptors += bagSize;
        for (size_t i = 0; i < bagSize; i++) {
            if (file.eof()) {
                throw std::runtime_error("Early EOF reached!");
            }
            features.back().push_back(cv::Mat(1, descriptorLength, CV_32F));
            file.read(reinterpret_cast<char*>(features.back().back().data), sizeof(float) * descriptorLength);
        }
    }
    std::printf("Finished loading descriptors from file.\n");
}

void saveDescriptors(const std::string& filename, const std::vector<std::vector<cv::Mat>>& descriptors) {
    if (descriptors.empty()) {
        std::printf("No descriptors to save!");
        return;
    }
    std::ofstream file(filename, std::ios::binary | std::ios::out | std::ios::trunc);
    uint32_t descriptorLength = static_cast<uint32_t>(descriptors[0][0].cols);
    file.write(reinterpret_cast<char*>(&descriptorLength), sizeof(uint32_t));
    for (const auto& descriptorVec : descriptors) {
        uint32_t bagSize = static_cast<uint32_t>(descriptorVec.size());
        file.write(reinterpret_cast<char*>(&bagSize), sizeof(uint32_t));
        for (const auto& descMat : descriptorVec) {
            cv::Mat contig = descMat.clone();
            cv::Mat tmp = descMat.isContinuous() ? descMat : descMat.clone();
            file.write(reinterpret_cast<char*>(contig.data), sizeof(float) * descriptorLength);
        }
    }
    std::printf("Finished saving descriptors to '%s'\n", filename.c_str());
}