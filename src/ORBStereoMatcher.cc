#include "StereoMatcher.h"
#include "ORBStereoMatcher.h"
#include "ORBmatcher.h"
#include "ORBextractor.h"

namespace ORB_SLAM2 {

ORBStereoMatcher::ORBStereoMatcher(const ORBextractor *pExtLeft, const ORBextractor *pExtRight)
: mpExtractorLeft(pExtLeft), mpExtractorRight(pExtRight) {

}

void ORBStereoMatcher::ComputeStereoMatches(const std::vector<cv::KeyPoint>& kpLeft,
const std::vector<cv::KeyPoint> &kpRight, const cv::Mat &descLeft,
const cv::Mat &descRight, const std::vector<float> &scaleFactors,
const std::vector<float> &invScaleFactors, float mb, float mbf,
std::vector<float> &vuRight, std::vector<float> &vDepth) const {

    const int Nl = kpLeft.size();
    const int Nr = kpRight.size();

    // initialize output vectors
    vuRight = std::vector<float>(Nl,-1.0f);
    vDepth = std::vector<float>(Nl,-1.0f);

    const int thOrbDist = (ORBmatcher::TH_HIGH+ORBmatcher::TH_LOW)/2;

    const int nRows = mpExtractorLeft->mvImagePyramid[0].rows;

    //Assign keypoints to row table
    vector<vector<size_t> > vRowIndices(nRows,vector<size_t>());

    for(int i=0; i<nRows; i++) {
        vRowIndices[i].reserve(200);
    }

    for(int iR=0; iR<Nr; iR++)
    {
        const cv::KeyPoint &kp = kpRight[iR];
        const float &kpY = kp.pt.y;
        const float r = 8.0f;
        const int maxr = ceil(kpY+r);
        const int minr = floor(kpY-r);

        for(int yi=minr;yi<=maxr;yi++) {
            vRowIndices[yi].push_back(iR);
        }
    }

    // Set limits for search
    const float minZ = mb;
    const float minD = 0;
    const float maxD = mbf / minZ;

    // For each left keypoint search a match in the right image
    vector<pair<int, int> > vDistIdx;
    vDistIdx.reserve(Nl);

    for(int iL=0; iL<Nl; iL++)
    { 
        const cv::KeyPoint &kpL = kpLeft[iL];
        const int &levelL = kpL.octave;
        const float &vL = kpL.pt.y;
        const float &uL = kpL.pt.x;

        const vector<size_t> &vCandidates = vRowIndices[vL];

        if(vCandidates.empty()) {
            continue;
        }

        const float minU = uL-maxD;
        const float maxU = uL-minD;

        if(maxU<0) {
            continue;
        }

        int bestDist = ORBmatcher::TH_HIGH;
        size_t bestIdxR = 0;

        const cv::Mat &dL = descLeft.row(iL);

        // Compare descriptor to right keypoints
        for(size_t iC=0; iC<vCandidates.size(); iC++)
        {
            const size_t iR = vCandidates[iC];
            const cv::KeyPoint &kpR = kpRight[iR];

            if(kpR.octave<levelL-1 || kpR.octave>levelL+1) {
                continue;
            }

            const float &uR = kpR.pt.x;

            if(uR>=minU && uR<=maxU)
            {
                const cv::Mat &dR = descRight.row(iR);
                const int dist = ORBmatcher::DescriptorDistance(dL,dR);

                if(dist<bestDist)
                {
                    bestDist = dist;
                    bestIdxR = iR;
                }
            }
        }

        // Subpixel match by correlation
        if(bestDist<thOrbDist)
        {
            // coordinates in image pyramid at keypoint scale
            const float uR0 = kpRight[bestIdxR].pt.x;
            const float scaleFactor = invScaleFactors[kpL.octave];
            const float scaleduL = round(kpL.pt.x*scaleFactor);
            const float scaledvL = round(kpL.pt.y*scaleFactor);
            const float scaleduR0 = round(uR0*scaleFactor);

            // sliding window search
            const int w = 5;
            cv::Mat IL = mpExtractorLeft->mvImagePyramid[kpL.octave].rowRange(scaledvL-w,scaledvL+w+1).colRange(scaleduL-w,scaleduL+w+1);
            IL.convertTo(IL,CV_32F);
            IL = IL - IL.at<float>(w,w) *cv::Mat::ones(IL.rows,IL.cols,CV_32F);

            int bestDist = INT_MAX;
            int bestincR = 0;
            const int L = 5;
            vector<float> vDists;
            vDists.resize(2*L+1);

            const float iniu = scaleduR0+L-w;
            const float endu = scaleduR0+L+w+1;
            if(iniu<0 || endu >= mpExtractorRight->mvImagePyramid[kpL.octave].cols) {
                continue;
            }

            for(int incR=-L; incR<=+L; incR++)
            {
                cv::Mat IR = mpExtractorRight->mvImagePyramid[kpL.octave].rowRange(scaledvL-w,scaledvL+w+1).colRange(scaleduR0+incR-w,scaleduR0+incR+w+1);
                IR.convertTo(IR,CV_32F);
                IR = IR - IR.at<float>(w,w) *cv::Mat::ones(IR.rows,IR.cols,CV_32F);

                float dist = cv::norm(IL,IR,cv::NORM_L1);
                if(dist<bestDist)
                {
                    bestDist = dist;
                    bestincR = incR;
                }

                vDists[L+incR] = dist;
            }

            if(bestincR == -L || bestincR == L) {
                continue;
            }

            // Sub-pixel match (Parabola fitting)
            const float dist1 = vDists[L+bestincR-1];
            const float dist2 = vDists[L+bestincR];
            const float dist3 = vDists[L+bestincR+1];
            
            const float deltaR = (dist1-dist3)/(2.0f*(dist1+dist3-2.0f*dist2));

            if(deltaR < -1 || deltaR > 1) {
                continue;
            }

            // Re-scaled coordinate
            float bestuR = scaleFactors[kpL.octave]*((float)scaleduR0+(float)bestincR+deltaR);

            float disparity = (uL-bestuR);

            if(disparity>=minD && disparity<maxD) {
                if(disparity<=0)
                {
                    disparity=0.01;
                    bestuR = uL-0.01;
                }
                vDepth[iL]=mbf/disparity;
                vuRight[iL] = bestuR;
                vDistIdx.push_back(pair<int,int>(bestDist,iL));
            }
        }
    }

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

} // ORB_SLAM2 