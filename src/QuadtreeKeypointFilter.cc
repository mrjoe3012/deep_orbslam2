#include "QuadtreeKeypointFilter.h"

namespace ORB_SLAM2 {

QuadtreeKeypointFilter::QuadtreeKeypointFilter(size_t nfeatures)
    : nfeatures(nfeatures) {}

std::vector<size_t> QuadtreeKeypointFilter::filter(const std::vector<cv::KeyPoint> &keypoints,
                                    size_t width, size_t height) const { 
  const double widthd = static_cast<double>(width);
  const double heightd = static_cast<double>(height);
  std::vector<Region> regions;
  regions.reserve(nfeatures);
  std::list<std::vector<size_t>> regionPoints;
  regionPoints.push_back(std::vector<size_t>(keypoints.size()));
  // firstr region contains all points
  for (size_t i = 0; i < keypoints.size(); i++) {
    regionPoints.front()[i] = i;
  }
  // early exit if there are less keypoints than desired number
  if (keypoints.size() <= nfeatures) {
    return regionPoints.front();
  }
  regions.push_back(Region{
      .x1 = 0.0,
      .y1 = 0.0,
      .x2 = widthd,
      .y2 = heightd,
      .nPoints = keypoints.size(),
      .points = regionPoints.begin(),
  });
  while (regions.size() < nfeatures) {
    std::pop_heap(regions.begin(), regions.end());
    Region maxRegion = regions.back();
    if (maxRegion.nPoints <= 1 || maxRegion.x2 - maxRegion.x1 <= 1 || maxRegion.y2 - maxRegion.y1 <= 1) {
      break;
    }
    std::vector<size_t> pointsTopLeft, pointsTopRight, pointsBottomLeft,
        pointsBottomRight;
    // use naive guess to try to avoid reallocations
    size_t expectedNumPoints = maxRegion.nPoints / 4;
    if (expectedNumPoints > 0) {
      pointsTopLeft.reserve(expectedNumPoints);
      pointsTopRight.reserve(expectedNumPoints);
      pointsBottomLeft.reserve(expectedNumPoints);
      pointsBottomRight.reserve(expectedNumPoints);
    }
    const double halfWidth = (maxRegion.x2 - maxRegion.x1) / 2;
    const double halfHeight = (maxRegion.y2 - maxRegion.y1) / 2;
    // assign points to their new regions
    for (size_t idx : *maxRegion.points) {
      const double x = keypoints[idx].pt.x;
      const double y = keypoints[idx].pt.y;
      if (x < maxRegion.x1 + halfWidth) {    // left side
        if (y < maxRegion.y1 + halfHeight) { // top-left
          pointsTopLeft.push_back(idx);
        } else { // bottom-left
          pointsBottomLeft.push_back(idx);
        }
      } else {  // right side
        if (y < maxRegion.y1 + halfHeight) { // top-right
          pointsTopRight.push_back(idx);
        } else { // bottom-right
          pointsBottomRight.push_back(idx);
        }
      }
    }
    // remove old region and its points
    regions.pop_back();
    regionPoints.erase(maxRegion.points);
    // add new regions and their points
    // top-left
    if (pointsTopLeft.size() > 0) {
      regionPoints.push_front(std::move(pointsTopLeft));
      regions.push_back(Region{
          .x1 = maxRegion.x1,
          .y1 = maxRegion.y1,
          .x2 = maxRegion.x1 + halfWidth,
          .y2 = maxRegion.y1 + halfHeight,
          .nPoints = regionPoints.front().size(),
          .points = regionPoints.begin(),
      });
      std::push_heap(regions.begin(), regions.end());
    }

    // top-right
    if (pointsTopRight.size() > 0) {
      regionPoints.push_front(std::move(pointsTopRight));
      regions.push_back(Region{
          .x1 = maxRegion.x1 + halfWidth,
          .y1 = maxRegion.y1,
          .x2 = maxRegion.x2,
          .y2 = maxRegion.y1 + halfHeight,
          .nPoints = regionPoints.front().size(),
          .points = regionPoints.begin(),
      });
      std::push_heap(regions.begin(), regions.end());
    }

    // bottom-left
    if (pointsBottomLeft.size() > 0) {
      regionPoints.push_front(std::move(pointsBottomLeft));
      regions.push_back(Region{
          .x1 = maxRegion.x1,
          .y1 = maxRegion.y1 + halfHeight,
          .x2 = maxRegion.x1 + halfWidth,
          .y2 = maxRegion.y2,
          .nPoints = regionPoints.front().size(),
          .points = regionPoints.begin(),
      });
      std::push_heap(regions.begin(), regions.end());
    }

    // bottom-right
    if (pointsBottomRight.size() > 0) {
      regionPoints.push_front(std::move(pointsBottomRight));
      regions.push_back(Region{
          .x1 = maxRegion.x1 + halfWidth,
          .y1 = maxRegion.y1 + halfHeight,
          .x2 = maxRegion.x2,
          .y2 = maxRegion.y2,
          .nPoints = regionPoints.front().size(),
          .points = regionPoints.begin(),
      });
      std::push_heap(regions.begin(), regions.end());
    }
  }
  // take the strongest keypoint from each region
  std::vector<size_t> finalIndices; 
  finalIndices.reserve(nfeatures);
  for (const Region& region : regions) {
    if (region.nPoints == 0) {
      continue;
    }
    auto maxit = std::max_element(
      (*region.points).begin(),
      (*region.points).end(),
      [&keypoints](size_t idx1, size_t idx2) {
        return keypoints[idx1].response < keypoints[idx2].response;
      }
    );
    finalIndices.push_back(*maxit);
    std::push_heap(finalIndices.begin(), finalIndices.end(), std::greater<size_t>());
  }
  return finalIndices;
}

} // namespace ORB_SLAM2
