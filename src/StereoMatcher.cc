#include "StereoMatcher.h"

namespace ORB_SLAM2 {

void StereoMatcher::OutlierRejection(std::vector<std::pair<float, int>>& vDistIdx,
std::vector<float>& vuRight, std::vector<float>& vDepth) const {
    sort(vDistIdx.begin(),vDistIdx.end());
    const float median = vDistIdx[vDistIdx.size()/2].first;
    const float thDist = 1.5f*1.4f*median;

    for(int i=vDistIdx.size()-1;i>=0;i--)
    {
        if(vDistIdx[i].first<thDist)
            break;
        else
        {
            vuRight[vDistIdx[i].second]=-1;
            vDepth[vDistIdx[i].second]=-1;
        }
    }
}

}  // namespace ORB_SLAM2
