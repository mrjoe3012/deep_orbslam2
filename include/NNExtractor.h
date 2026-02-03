#ifndef NN_EXTRACTOR_H_
#define NN_EXTRACTOR_H_

#include "KeypointExtractor.h"
#include <mutex>

extern "C" {
    struct _zmsg_t;
    struct _zsock_t;
}

using zmsg_t = _zmsg_t;
using zsock_t = _zsock_t;

namespace ORB_SLAM2 {

struct NNExtractorParameters : ExtractorParameters {
    std::string pythonPath;
    std::string serverScriptPath;
    std::string socketPath;
};

/**
 * @brief This class allows the use of neural network based keypoint
 * extractors. It doesn't implement them directly, but relies on a
 * python script running a zmq server which hosts the models and processes
 * images on demand.
 */
class NNExtractor : public KeypointExtractor {
public:
    NNExtractor(const ExtractorParameters *pParams, const std::string &modelName);
    virtual ~NNExtractor();

    virtual void operator()(cv::InputArray image, cv::InputArray imageColor,
        std::vector<cv::KeyPoint>& keypoints,
        cv::OutputArray descriptors) override;

private:
    void startPythonServer();
    void closePythonServer();
    void selectModel(const std::string &name);
    void checkReply(zmsg_t* pMsg) const;

    zsock_t *pClient;
    std::string pythonPath, serverScriptPath, socketName;
    int childPid;
    uint32_t descriptorLength = 0;
    std::mutex lock;
};

}  // namespace ORB_SLAM2

#endif  // NN_EXTRACTOR_H_
