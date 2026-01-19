#ifndef F_REAL_
#define F_REAL_

#include "Thirdparty/DBoW2/DBoW2/FClass.h"
#include <opencv2/core.hpp>
#include <numeric>
#include <sstream>
#include <Eigen/Dense>
#include <thread>

namespace ORB_SLAM2 {

/**
 * @brief Class for manipulating arbitrary length real-valued descriptors.
 *
 */
template<size_t NDimensions>
class FReal : protected DBoW2::FClass {
public:
    typedef cv::Mat TDescriptor;
    typedef const TDescriptor* DPtr;
    static const size_t L = NDimensions;

    inline static int dimensions() {
        return L;
    }

    static void meanValue(const std::vector<DPtr> &descriptors, TDescriptor &mean) {
        if (descriptors.empty()) {
            mean.release();
            return;
        } else if (descriptors.size() == 1) {
            mean = descriptors[0]->clone();
            return;
        }
        unsigned int nCores = std::max(1u, std::thread::hardware_concurrency());
        unsigned int nThreads = 1;
        const size_t nDescriptors = descriptors.size();
        if (nDescriptors >= 5000) {
            nThreads = nCores;
        }
        std::vector<std::thread> workers;
        std::vector<Eigen::ArrayXf> sums(nThreads, Eigen::ArrayXf::Zero(L));
        workers.reserve(nThreads);
        for (size_t threadNum = 0; threadNum < nThreads; threadNum++) {
            Eigen::ArrayXf& threadSum = sums[threadNum];
            workers.push_back(std::thread(
                [&, threadNum]{
                    size_t perThread = (nDescriptors / nThreads) + 1;
                    size_t startIdx = threadNum * perThread;
                    size_t endIdx = (threadNum + 1) * perThread;
                    for (size_t i = startIdx; i < nDescriptors && i < endIdx; i++) {
                        Eigen::Map<const Eigen::ArrayXf> descMap(descriptors[i]->ptr<float>(), L);
                        threadSum += descMap;
                    }
                }
            ));
        }
        for (auto& thread : workers) {
            thread.join();
        }
        mean = cv::Mat::zeros(1, L, CV_32F);
        Eigen::Map<Eigen::ArrayXf> meanMap(mean.ptr<float>(), L);
        for (const auto& sum : sums) {
            meanMap += sum;
        }
        meanMap /= nDescriptors;
    }

    static double distance (const TDescriptor &a, const TDescriptor &b) {
        Eigen::Map<const Eigen::ArrayXf> aMap(a.ptr<float>(), L);
        Eigen::Map<const Eigen::ArrayXf> bMap(b.ptr<float>(), L);
        return (aMap - bMap).square().sum();
    }

    static std::string toString(const TDescriptor &a) {
        const float *pA = a.ptr<float>();
        std::stringstream stream;
        for (size_t i = 0; i < L; i++) {
            if (i != 0) {
                stream << " ";
            }
            stream << std::to_string(pA[i]);
        }
        return stream.str();
    }

    static void fromString(TDescriptor& a, const std::string& s)
    {
        a = cv::Mat(1, L, CV_32F);
        std::stringstream stream(s);
        float* pA = a.ptr<float>();

        for (size_t i = 0; i < L; ++i) {
            float val;
            stream >> val;
            if (!stream.fail()) {
                pA[i] = val;
            }
        }
    }

    static void toMat32F(const std::vector<TDescriptor> &descriptors, cv::Mat &mat) {
        mat = cv::Mat(descriptors.size(), L, CV_32F);
        for (size_t i = 0; i < descriptors.size(); i++) {
            descriptors[i].copyTo(mat.row(i));
        }
    }
};

}  // namespace ORB_SLAM2

#endif  // F_REAL_
