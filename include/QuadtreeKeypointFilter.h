#ifndef QUADTREE_KEYPOINT_FILTER_H_
#define QUADTREE_KEYPOINT_FILTER_H_

#include <opencv2/core.hpp>
#include <cstddef>
#include <vector>
#include <list>

namespace ORB_SLAM2 {

class QuadtreeKeypointFilter {
public:
  QuadtreeKeypointFilter(size_t nfeatures);

  /**
   * @brief Filters out roughly nfeatures in place using a quadtree algorith,:
   * 1. while n regions < nfeatures, split biggest region into four
   * 2. then take best point from each region
   * 
   * @param keypoints The keypoints to filter.
   * @param width The width of the image in pixels
   * @param height The height of the image in pixels
   * @return Indices of the keypoints in a min-heap.
   */
  std::vector<size_t> filter(const std::vector<cv::KeyPoint>& keypoints, size_t width, size_t height) const;

private:
  size_t nfeatures;

  struct Region {
    double x1, y1, x2, y2;
    size_t nPoints;
    std::list<std::vector<size_t>>::iterator points;

    inline bool operator<(const Region& rhs) {
      return nPoints < rhs.nPoints;
    }
  };
};

}  // namespace ORB_SLAM2

#endif  // QUADTREE_KEYPOINT_FILTER_H_
