#include "NNExtractor.h"
#include <cstdio>
#include <unistd.h>
#include <filesystem>
#include <sys/wait.h>
#include <czmq.h>
#include "QuadtreeKeypointFilter.h"
#include <opencv2/imgproc.hpp>

namespace fs = std::filesystem;

namespace ORB_SLAM2 {

NNExtractor::NNExtractor(const ExtractorParameters *pParams, const std::string& modelName)
: KeypointExtractor(pParams) {
    const NNExtractorParameters &pNNParams = dynamic_cast<const NNExtractorParameters&>(*pParams);
    pythonPath = pNNParams.pythonPath;
    serverScriptPath = pNNParams.serverScriptPath;
    socketName = pNNParams.socketPath;
    startPythonServer();
    pClient = zsock_new(ZMQ_REQ);
    zsock_connect(pClient, "ipc://%s", socketName.c_str());
    selectModel(modelName);
}

NNExtractor::~NNExtractor() {
    closePythonServer();
    zsock_destroy(&pClient);
}

void NNExtractor::startPythonServer() {
    std::printf("Starting python server...\n");
    int pid = fork();
    if (pid == -1) {
        throw std::runtime_error("Fork failed.");
    }
    if (pid == 0) {
        int fd = open("server.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd == -1) {
            throw std::runtime_error("Unable to open file server.log");
        }
        dup2(fd, STDOUT_FILENO);
        dup2(fd, STDERR_FILENO);
        close(fd);
        fs::path scriptPath = fs::path(serverScriptPath);
        std::string workDir = scriptPath.parent_path().string();
        fs::path interpPath(pythonPath);
        std::string interpreterFilename = interpPath.filename().string();
        std::string interpreterParent = interpPath.parent_path().string();
        const char *pathFmt = "PATH=%s:";
        size_t venvBinLen = 1 + std::snprintf(nullptr, 0, pathFmt, interpreterParent.c_str());
        std::unique_ptr<char[]> envPath(new char[venvBinLen]);
        std::snprintf(envPath.get(), venvBinLen, pathFmt, interpreterParent.c_str());
        char *env[] = {
            envPath.get(),
            nullptr};
        if(chdir(workDir.c_str()) != 0) {
            throw std::runtime_error("chdir failed.");
        }
        execle(pythonPath.c_str(), interpreterFilename.c_str(), serverScriptPath.c_str(),
            socketName.c_str(), static_cast<char*>(nullptr), env);
        std::string("execl failed.\n");
        exit(1);
    } else {
        std::printf("Started child process with PID %d\n", pid);
        childPid = pid;
    }
}

void NNExtractor::closePythonServer() {
    static const char metadataJson[] = "{\"request\" : {\"type\" : \"shutdown_server\"}}";
    std::printf("Closing python server...\n");
    zmsg_t *pMsg = zmsg_new();
    zframe_t *pFrame = zframe_new(metadataJson, sizeof(metadataJson));
    zmsg_append(pMsg, &pFrame);
    zmsg_send(&pMsg, pClient);
    pMsg = zmsg_recv(pClient);
    checkReply(pMsg);
    zmsg_destroy(&pMsg);
    std::printf("Waiting for child process to exit...\n");
    int status;
    waitpid(childPid, &status, 0);
    std::printf("Child process has exited.\n");
}

void NNExtractor::selectModel(const std::string& modelName) {
    std::printf("Selecting model '%s'\n", modelName.c_str());
    static const char metadataJsonFmt[] = "{\"request\" : {\"type\" : \"select_detector\", \"detector_name\" : \"%s\"}}";
    int reqSize = std::snprintf(nullptr, 0, metadataJsonFmt, modelName.c_str()) + 1;
    std::unique_ptr<char[]> metadataJson(new char[reqSize]);
    std::snprintf(metadataJson.get(), reqSize, metadataJsonFmt, modelName.c_str());
    zmsg_t *pMsg = zmsg_new();
    zframe_t *pFrame = zframe_new(metadataJson.get(), sizeof(char) * reqSize);
    zmsg_append(pMsg, &pFrame);
    zmsg_send(&pMsg, pClient);
    pMsg = zmsg_recv(pClient);
    checkReply(pMsg);
    pFrame = zmsg_pop(pMsg);
    if (!pFrame) {
        throw std::runtime_error("Missing descriptor length frame!");
    }
    size_t descLengthSize = zframe_size(pFrame);
    if (descLengthSize != sizeof(uint32_t)) {
        throw std::runtime_error("Unexpected message length for descriptor length frame!");
    }
    descriptorLength = *reinterpret_cast<uint32_t*>(zframe_data(pFrame));
    zframe_destroy(&pFrame);
    zmsg_destroy(&pMsg);
}

void NNExtractor::checkReply(zmsg_t *pMsg) const {
    if (!pMsg) {
        throw std::runtime_error("Python server failed to send a reply!");
    }
    zframe_t *pFrame = zmsg_pop(pMsg);
    if (!pFrame) {
        throw std::runtime_error("First frame of reply was null!");
    }
    size_t size = zframe_size(pFrame);
    if (size != sizeof(uint32_t)) {
        throw std::runtime_error("Unexpected size for status code! Expected uint32_t!");
    }
    uint32_t statusCode = *reinterpret_cast<uint32_t*>(zframe_data(pFrame));
    zframe_destroy(&pFrame);
    if (statusCode != 0) {
        pFrame = zmsg_pop(pMsg);
        if (!pFrame) {
            throw std::runtime_error("Nonzero status code received from the server! No error message received.");
        }
        size_t messageLen = zframe_size(pFrame);
        std::string errorMsg(reinterpret_cast<char*>(zframe_data(pFrame)), messageLen);
        throw std::runtime_error(std::move(errorMsg));
    }
}

void NNExtractor::operator()(cv::InputArray imageGray, cv::InputArray imageColor,
std::vector<cv::KeyPoint> &keypoints, cv::OutputArray descriptors) {
    (void)imageGray;
    std::lock_guard<std::mutex> guard(lock);
    if (imageColor.type() != CV_8UC3) {
        throw std::runtime_error("Image was not in 3 channel uint format!");
    }
    zmsg_t *pMsg = zmsg_new();
    const char metadataFmt[] = "{\"request\" : {\"type\" : \"process_image\", \"width\" : %d, \"height\" : %d}}";
    const int width = imageColor.cols();
    const int height = imageColor.rows();
    size_t reqSize = 1 + std::snprintf(nullptr, 0, metadataFmt, width, height);
    std::unique_ptr<char[]> metadataJson(new char[reqSize]);
    std::snprintf(metadataJson.get(), reqSize, metadataFmt, width, height);
    zframe_t *pFrame = zframe_new(metadataJson.get(), sizeof(char) * reqSize);
    zmsg_append(pMsg, &pFrame);
    uint8_t *imageData = nullptr;
    size_t nElements = width * height * 3;
    std::vector<uint8_t> packedData;  // only used if imageData not contiguous
    if (imageColor.isContinuous()) {
        imageData = imageColor.getMat().data;
    } else {
        packedData.resize(width * height * 3);
        for (int i = 0; i < height; i++) {
            uint8_t *pRow = imageColor.getMat().ptr<uint8_t>(i);
            std::memcpy(
                packedData.data() + i * width * 3,
                pRow,
                sizeof(uint8_t) * width * 3
            );
        }
        imageData = packedData.data();
    }
    pFrame = zframe_new(imageData, nElements * sizeof(uint8_t));
    zmsg_append(pMsg, &pFrame);
    zmsg_send(&pMsg, pClient);
    pMsg = zmsg_recv(pClient);
    checkReply(pMsg);
    pFrame = zmsg_pop(pMsg);
    if (!pFrame) {
        throw std::runtime_error("Missing n keypoints frame!");
    }
    size_t nKpSize = zframe_size(pFrame);
    if (nKpSize != sizeof(uint32_t)) {
        throw std::runtime_error("Unexpected message length for n keypoints!");
    }
    uint32_t nKeypoints = *reinterpret_cast<uint32_t*>(zframe_data(pFrame));
    zframe_destroy(&pFrame);
    pFrame = zmsg_pop(pMsg);
    if (!pFrame) {
        throw std::runtime_error("Missing keypoints/score frame");
    }
    size_t kpsArraySize = zframe_size(pFrame);
    if (kpsArraySize != sizeof(float) * nKeypoints * 3) {
        throw std::runtime_error("Unexpected message length for keypoints/scores.");
    }
    cv::Mat kpScore(nKeypoints, 3, CV_32F);
    std::memcpy(kpScore.data, zframe_data(pFrame), kpsArraySize);
    zframe_destroy(&pFrame);
    pFrame = zmsg_pop(pMsg);
    if (!pFrame) {
        throw std::runtime_error("Missing descriptors frame!");
    }
    size_t descArraySize = zframe_size(pFrame);
    if (descArraySize != sizeof(float) * descriptorLength * nKeypoints) {
        throw std::runtime_error("Unexpected message length for descriptor array.");
    }
    cv::Mat desc(nKeypoints, descriptorLength, CV_32F);
    std::memcpy(desc.data, zframe_data(pFrame), descArraySize);
    zframe_destroy(&pFrame);
    pFrame = zmsg_pop(pMsg);
    zmsg_destroy(&pMsg);
    // filter out only the top keypoints using a quadtree
    keypoints.clear();
    keypoints.reserve(nKeypoints);
    for (size_t i = 0; i < nKeypoints; i++) {
        cv::KeyPoint kp;
        kp.pt.x = kpScore.at<float>(i, 0);
        kp.pt.y = kpScore.at<float>(i, 1);
        kp.response = kpScore.at<float>(i, 2);
        kp.octave = 0;
        keypoints.push_back(kp);
    }
    QuadtreeKeypointFilter qaudtree(nfeatures);
    auto indices = qaudtree.filter(keypoints, static_cast<size_t>(width), static_cast<size_t>(height));
    descriptors.create(indices.size(), descriptorLength, CV_32F);
    float *pDescriptorsArr = descriptors.getMat().ptr<float>();
    float *pDescriptorsMat = desc.ptr<float>();
    size_t i = 0;
    while (!indices.empty()) {
        std::pop_heap(indices.begin(), indices.end(), std::greater<size_t>());
        size_t idx = indices.back();
        indices.pop_back();
        std::memcpy(
            pDescriptorsArr + i * descriptorLength,
            pDescriptorsMat + idx * descriptorLength,
            sizeof(float) * descriptorLength
        );
        keypoints[i] = keypoints[idx];
        i++;
    }
    keypoints.resize(i);
}

}  // namespace ORB_SLAM2
