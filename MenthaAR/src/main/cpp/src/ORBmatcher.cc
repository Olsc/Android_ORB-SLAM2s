/**
* This file is part of ORB-SLAM2.
*
* Copyright (C) 2014-2016 Raúl Mur-Artal <raulmur at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/raulmur/ORB_SLAM2>
*
* ORB-SLAM2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with ORB-SLAM2. If not, see <http://www.gnu.org/licenses/>.
*/

/*
 * This project is based on ORB-SLAM2.
 *
 * The ORB-SLAM2 project was ported to the Android platform by Ads
 * under the GitHub account Martin20150405 in 2017.
 *
 * Starting from August 25, 2025, Olsc began modifying this project.
 * On the basis of the original project, functions such as map saving,
 * map loading, and relocalization were added.
 *
 * This project is distributed under the GNU General Public License
 * version 3, together with ORB-SLAM2.
 */

#include "Config.h"
#include "ORBmatcher.h"
#include "mcv/mcv.h"
#include <cstdint>
#include <climits>

#if defined(_MSC_VER)
#  include <intrin.h>   // __popcnt64 (MSVC 映射为单条 POPCNT 指令)
#endif
#include <cstring>

#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

using namespace std;

namespace ORB_SLAM2
{

// 辅助内联函数：用于在 HBST 树中快速查找对应描述子的叶子节点
inline const HBSTNode* FindHBSTLeafNode(const HBSTTree* tree, const HBSTMatchable::Descriptor &desc) {
    if (!tree) return nullptr;
    const HBSTNode* node = tree->root();
    while (node && node->hasLeafs()) {
        node = desc[node->indexSplitBit()] ? node->right : node->left;
    }
    return node;
}

// Fuse 预快照条目：这些字段在进入目标关键帧循环前一次性读出并固定
struct FuseItem {
    MapPoint* pMP;
    mcv::Point3f P; // 世界坐标
    mcv::Point3f N; // 观测方向法向
    float minInv, maxInv; // 深度不变范围（已平方）
    float maxDistance; // PredictScale 所需 mfMaxDistance
    uint8_t desc[ORB_DESC_COLS];
};

const int ORBmatcher::TH_HIGH = ORB_MATCHER_TH_HIGH;
const int ORBmatcher::TH_LOW = ORB_MATCHER_TH_LOW;
const int ORBmatcher::HISTO_LENGTH = ORB_MATCHER_HISTO_LENGTH;

ORBmatcher::ORBmatcher(float nnratio, bool checkOri): mfNNratio(nnratio), mbCheckOrientation(checkOri)
{
}

int ORBmatcher::SearchByProjection(Frame &F, const vector<MapPoint*> &vpMapPoints, const float th)
{
    int nmatches=0;

    const bool bFactor = th!=1.0;

    for(size_t iMP=0; iMP<vpMapPoints.size(); iMP++)
    {
        MapPoint* pMP = vpMapPoints[iMP];
        if(!pMP->mbTrackInView)
            continue;

        if(pMP->isBad())
            continue;

        const int &nPredictedLevel = pMP->mnTrackScaleLevel;

        // 窗口大小取决于视角方向
        float r = RadiusByViewingCos(pMP->mTrackViewCos);

        if(bFactor)
            r*=th;

        // 半径搜索（本函数内单点串行，无嵌套）
        static thread_local std::vector<size_t> s_vIndices;
        s_vIndices.clear();
        F.GetFeaturesInArea(pMP->mTrackProjX,pMP->mTrackProjY,r*F.mvScaleFactors[nPredictedLevel],s_vIndices,nPredictedLevel-1,nPredictedLevel);

        const vector<size_t>& vIndices = s_vIndices;
        if(vIndices.empty())
            continue;

        // 读取该点描述子；没有描述子的点不能用全零描述子参与匹配
        uint8_t MPdescriptor[ORB_DESC_COLS];
        if(!pMP->GetDescriptor(MPdescriptor))
            continue;

        int bestDist=256;
        int bestLevel= -1;
        int bestDist2=256;
        int bestLevel2 = -1;
        int bestIdx =-1 ;

        // 获取附近关键点的最佳和次佳匹配
        for(vector<size_t>::const_iterator vit=vIndices.begin(), vend=vIndices.end(); vit!=vend; vit++)
        {
            const size_t idx = *vit;

            if(F.mvpMapPoints[idx])
                if(F.mvpMapPoints[idx]->Observations()>0)
                    continue;

            const int dist = DescriptorDistance(MPdescriptor, F.mDescriptors.ptr<uint8_t>(idx));

            if(dist<bestDist)
            {
                bestDist2=bestDist;
                bestDist=dist;
                bestLevel2 = bestLevel;
                bestLevel = F.mvKeysUn[idx].octave;
                bestIdx=idx;
                if (bestDist == 0) break; // 零距离无法被超越
            }
            else if(dist<bestDist2)
            {
                bestLevel2 = F.mvKeysUn[idx].octave;
                bestDist2=dist;
            }
        }

        // 对次佳匹配应用比例（仅当最佳和次佳在同一尺度级别时）
        if(bestDist<=TH_HIGH)
        {
            if(bestLevel==bestLevel2 && bestDist>mfNNratio*bestDist2)
                continue;

            F.mvpMapPoints[bestIdx]=pMP;
            nmatches++;
        }
    }

    return nmatches;
}

float ORBmatcher::RadiusByViewingCos(const float &viewCos)
{
    if(viewCos>ORB_MATCHER_VIEW_COS_TH)
        return MATCH_RADIUS_NEAR;
    else
        return MATCH_RADIUS_FAR;
}

int ORBmatcher::SearchByHBST(KeyFrame* pKF,Frame &F, vector<MapPoint*> &vpMapPointMatches)
{
    if(!pKF || pKF->isBad())
        return 0;

    const vector<MapPoint*> vpMapPointsKF = pKF->GetMapPointMatches();
    vpMapPointMatches = vector<MapPoint*>(F.N,nullptr);

    int nmatches=0;

    // 每线程独立的旋转直方图，用前 clear
    static thread_local vector<int> rotHist[HISTO_LENGTH];
    static thread_local bool rotHistInit = false;
    if(!rotHistInit){
        for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].reserve(ROT_HIST_RESERVE);
        rotHistInit = true;
    }
    for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].clear();
    const float factor = 1.0f/HISTO_LENGTH; // 与上游一致：实际箱宽 30°，ComputeThreeMaxima 保留 90° 跨度；改为 12° 箱后实机重定位/回环匹配明显变少

    if(pKF->mDescriptors.empty() || F.mDescriptors.empty())
        return 0;

    const int nKFDescriptors = pKF->mDescriptors.rows;
    if (vpMapPointsKF.size() < static_cast<size_t>(nKFDescriptors))
        return 0;

    const int nFDescriptors = F.mDescriptors.rows;

    std::shared_ptr<HBSTTree> treeKF = pKF->GetHBSTTree();
    if (!treeKF)
        return 0;
    const auto& matchablesKF = treeKF->matchables();

    std::shared_ptr<HBSTTree> treeF = F.GetHBSTTree();
    if (!treeF)
        return 0;

    for(int iKF=0; iKF<nKFDescriptors; iKF++)
    {
        MapPoint* pMP = vpMapPointsKF[iKF];
        if(!pMP || pMP->isBad())
            continue;

        // 直接从关键帧预构建的 HBST 树中获取 bitset 描述子
        const HBSTMatchable::Descriptor &descKF = matchablesKF[iKF]->descriptor;

        // 使用辅助内联函数遍历查找叶子节点
        const HBSTNode* node_current = FindHBSTLeafNode(treeF.get(), descKF);
        if(!node_current)
            continue;

        const auto& candidates = node_current->getMatchables();

        int bestDist1 = ORB_MAX_DISTANCE;
        int bestIdxF = -1;
        int bestDist2 = ORB_MAX_DISTANCE;

        for (const auto* candidate : candidates) {
            size_t realIdxF = candidate->singleObject();

            if (vpMapPointMatches[realIdxF])
                continue;

            // 直接在 bitset 上通过异或和计数来计算汉明距离
            const int dist = (descKF ^ candidate->descriptor).count();

            if (dist < bestDist1) {
                bestDist2 = bestDist1;
                bestDist1 = dist;
                bestIdxF = realIdxF;
            } else if (dist < bestDist2) {
                bestDist2 = dist;
            }
        }

        if (bestDist1 <= TH_LOW) {
            // 尺度一致性检查：若金字塔层级差异过大，增加等效距离
            if (mbCheckOrientation) {
                int scaleKF_i = pKF->mvKeysUn[iKF].octave;
                int scaleF_i = F.mvKeys[bestIdxF].octave;
                float scaleDiff = fabs(static_cast<float>(scaleKF_i - scaleF_i));
                if (scaleDiff > MATCH_SCALE_DIFF_TH) {
                    // 尺度差异过大，增加等效距离减少其被选中的概率
                    float effectiveDist = bestDist1 * (1.0f + scaleDiff * MATCH_SCALE_PENALTY);
                    if (effectiveDist > TH_LOW) {
                        continue; // 等效距离超过阈值，丢弃此匹配
                    }
                    // 仍接受但降低ratio test的实际约束
                    if (static_cast<float>(bestDist1) < mfNNratio * static_cast<float>(bestDist2) * (1.0f + scaleDiff * MATCH_SCALE_RATIO_RELAX)) {
                        vpMapPointMatches[bestIdxF] = pMP;
                        float rot = pKF->mvKeysUn[iKF].angle - F.mvKeys[bestIdxF].angle;
                        if (rot < 0.0) rot += 360.0f;
                        int bin = round(rot * factor);
                        if (bin == 360 / HISTO_LENGTH) bin = 0;
                        assert(bin >= 0 && bin < HISTO_LENGTH);
                        rotHist[bin].push_back(bestIdxF);
                        nmatches++;
                    }
                } else {
                    if (static_cast<float>(bestDist1) < mfNNratio * static_cast<float>(bestDist2)) {
                        vpMapPointMatches[bestIdxF] = pMP;
                        float rot = pKF->mvKeysUn[iKF].angle - F.mvKeys[bestIdxF].angle;
                        if (rot < 0.0) rot += 360.0f;
                        int bin = round(rot * factor);
                        if (bin == 360 / HISTO_LENGTH) bin = 0;
                        assert(bin >= 0 && bin < HISTO_LENGTH);
                        rotHist[bin].push_back(bestIdxF);
                        nmatches++;
                    }
                }
            } else {
                if (static_cast<float>(bestDist1) < mfNNratio * static_cast<float>(bestDist2)) {
                    vpMapPointMatches[bestIdxF] = pMP;
                    nmatches++;
                }
            }
        }
    }

    if (mbCheckOrientation) {
        // 小样本时跳过旋转直方图过滤：当匹配总数不足时，旋转直方图的主方向统计不可靠，过滤会过度剔除有效匹配。
        if (nmatches >= HISTO_LENGTH) {
            int ind1 = -1;
            int ind2 = -1;
            int ind3 = -1;

            ComputeThreeMaxima(rotHist, HISTO_LENGTH, ind1, ind2, ind3);

            for (int i = 0; i < HISTO_LENGTH; i++) {
                if (i == ind1 || i == ind2 || i == ind3)
                    continue;
                for (size_t j = 0, jend = rotHist[i].size(); j < jend; j++) {
                    vpMapPointMatches[rotHist[i][j]] = nullptr;
                    nmatches--;
                }
            }
        }
    }

    return nmatches;
}

int ORBmatcher::SearchByProjection(KeyFrame* pKF, mcv::Mat Scw, const vector<MapPoint*> &vpPoints, vector<MapPoint*> &vpMatched, int th)
{
    // 获取校准参数用于后续投影
    const float &fx = pKF->fx;
    const float &fy = pKF->fy;
    const float &cx = pKF->cx;
    const float &cy = pKF->cy;

    // 分解 Scw
    mcv::Mat sRcw = Scw.rowRange(0,3).colRange(0,3);
    const float scw = sqrt(sRcw.row(0).dot(sRcw.row(0)));

    const float inv_scw = 1.0f/scw;
    mcv::Mat Rcw = sRcw * inv_scw;
    mcv::Mat tcw = Scw.rowRange(0,3).col(3) * inv_scw;
    mcv::Mat Ow = -Rcw.t()*tcw;

    const float R00 = Rcw.at<float>(0,0), R01 = Rcw.at<float>(0,1), R02 = Rcw.at<float>(0,2);
    const float R10 = Rcw.at<float>(1,0), R11 = Rcw.at<float>(1,1), R12 = Rcw.at<float>(1,2);
    const float R20 = Rcw.at<float>(2,0), R21 = Rcw.at<float>(2,1), R22 = Rcw.at<float>(2,2);
    const float tx = tcw.at<float>(0), ty = tcw.at<float>(1), tz = tcw.at<float>(2);
    const float Ox = Ow.at<float>(0), Oy = Ow.at<float>(1), Oz = Ow.at<float>(2);

    // 关键帧中已找到的地图点集合
    MapPointSet spAlreadyFound(vpMatched.begin(), vpMatched.end());
    spAlreadyFound.erase(nullptr);

    int nmatches=0;

    // 对每个候选地图点进行投影和匹配
    for(int iMP=0, iendMP=vpPoints.size(); iMP<iendMP; iMP++)
    {
        MapPoint* pMP = vpPoints[iMP];

        // 跳过坏的地图点与已匹配的点
        if(pMP->isBad() || spAlreadyFound.count(pMP))
            continue;

        // 获取3D坐标
        mcv::Point3f p3Dw;
        pMP->GetWorldPos(p3Dw);

        // 转换到相机坐标系
        const float p3DcX = R00 * p3Dw.x + R01 * p3Dw.y + R02 * p3Dw.z + tx;
        const float p3DcY = R10 * p3Dw.x + R11 * p3Dw.y + R12 * p3Dw.z + ty;
        const float p3DcZ = R20 * p3Dw.x + R21 * p3Dw.y + R22 * p3Dw.z + tz;

        // 深度必须为正
        if(p3DcZ<0.0f)
            continue;

        // 投影到图像
        const float invz = 1.0f/p3DcZ;
        const float x = p3DcX*invz;
        const float y = p3DcY*invz;

        const float u = fx*x+cx;
        const float v = fy*y+cy;

        // 点必须在图像内部
        if(!pKF->IsInImage(u,v))
            continue;

        // 深度必须在点的尺度不变区域内
        const float maxDistance = pMP->GetMaxDistanceInvariance();
        const float minDistance = pMP->GetMinDistanceInvariance();

        const float POx = p3Dw.x - Ox;
        const float POy = p3Dw.y - Oy;
        const float POz = p3Dw.z - Oz;
        const float distSq = POx*POx + POy*POy + POz*POz;

        if(distSq < minDistance*minDistance || distSq > maxDistance*maxDistance)
            continue;

        // 观察角度过滤
        mcv::Point3f Pn;
        pMP->GetNormal(Pn);
        const float dotVal = POx*Pn.x + POy*Pn.y + POz*Pn.z;
        if(dotVal < 0.0f || dotVal*dotVal < MATCH_VIEW_COS_SQ_TH*distSq)
            continue;

        const float dist = sqrt(distSq);

        int nPredictedLevel = pMP->PredictScale(dist,pKF);

        // 在半径内搜索
        const float radius = th*pKF->mvScaleFactors[nPredictedLevel];

        static thread_local std::vector<size_t> s_vIndices;
        s_vIndices.clear();
        pKF->GetFeaturesInArea(u,v,radius,s_vIndices);

        const vector<size_t>& vIndices = s_vIndices;
        if(vIndices.empty())
            continue;

        // 匹配半径内最相似的关键点
        uint8_t dMP[ORB_DESC_COLS];
        pMP->GetDescriptor(dMP);

        int bestDist = ORB_MAX_DISTANCE;
        int bestIdx = -1;
        for(vector<size_t>::const_iterator vit=vIndices.begin(), vend=vIndices.end(); vit!=vend; vit++)
        {
            const size_t idx = *vit;
            if(vpMatched[idx])
                continue;

            const int &kpLevel= pKF->mvKeysUn[idx].octave;

            if(kpLevel<nPredictedLevel-1 || kpLevel>nPredictedLevel)
                continue;

            const int descriptorDistance = DescriptorDistance(dMP, pKF->mDescriptors.ptr<uint8_t>(idx));

            if(descriptorDistance<bestDist)
            {
                bestDist = descriptorDistance;
                bestIdx = idx;
                if (bestDist == 0) break;
            }
        }

        if(bestDist<=TH_LOW)
        {
            vpMatched[bestIdx]=pMP;
            nmatches++;
        }

    }

    return nmatches;
}

int ORBmatcher::SearchForInitialization(Frame &F1, Frame &F2, vector<mcv::Point2f> &vbPrevMatched, vector<int> &vnMatches12, int windowSize, int minimum)
{
    int nmatches=0;
    vnMatches12 = vector<int>(F1.mvKeysUn.size(),-1);

    // 每线程独立的旋转直方图，用前 clear
    static thread_local vector<int> rotHist[HISTO_LENGTH];
    static thread_local bool rotHistInit = false;
    if(!rotHistInit){
        for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].reserve(ROT_HIST_RESERVE);
        rotHistInit = true;
    }
    for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].clear();
    const float factor = 1.0f/HISTO_LENGTH; // 与上游一致：实际箱宽 30°，ComputeThreeMaxima 保留 90° 跨度；改为 12° 箱后实机重定位/回环匹配明显变少

    vector<int> vMatchedDistance(F2.mvKeysUn.size(),INT_MAX);
    vector<int> vnMatches21(F2.mvKeysUn.size(),-1);
    int remaining = 0;
    if (minimum > 0)
        for (const auto& kp : F1.mvKeysUn) remaining += kp.octave <= 0;
    for(size_t i1=0, iend1=F1.mvKeysUn.size(); i1<iend1; i1++)
    {
        mcv::KeyPoint kp1 = F1.mvKeysUn[i1];
        int level1 = kp1.octave;
        if(level1>0)
            continue;
        if (minimum > 0) {
            // At most one new match per remaining feature, before orientation rejection.
            if (remaining + nmatches < minimum) return -1;
            --remaining;
        }
        // 半径搜索（本函数内单点串行，无嵌套）
        static thread_local std::vector<size_t> s_vIndices2;
        s_vIndices2.clear();
        F2.GetFeaturesInArea(vbPrevMatched[i1].x,vbPrevMatched[i1].y, windowSize,s_vIndices2,level1,level1);

        const vector<size_t>& vIndices2 = s_vIndices2;
        if(vIndices2.empty())
            continue;

        const uint8_t* d1 = F1.mDescriptors.ptr<uint8_t>(i1);

        int bestDist = INT_MAX;
        int bestDist2 = INT_MAX;
        int bestIdx2 = -1;

        for(vector<size_t>::const_iterator vit=vIndices2.begin(); vit!=vIndices2.end(); vit++)
        {
            size_t i2 = *vit;

            const uint8_t* d2 = F2.mDescriptors.ptr<uint8_t>(i2);

            int dist = DescriptorDistance(d1,d2);

            if(vMatchedDistance[i2]<=dist)
                continue;

            if(dist<bestDist)
            {
                bestDist2=bestDist;
                bestDist=dist;
                bestIdx2=i2;
            }
            else if(dist<bestDist2)
            {
                bestDist2=dist;
            }
        }

        if(bestDist<=TH_LOW)
        {
            if(bestDist<(float)bestDist2*mfNNratio)
            {
                if(vnMatches21[bestIdx2]>=0)
                {
                    vnMatches12[vnMatches21[bestIdx2]]=-1;
                    nmatches--;
                }
                vnMatches12[i1]=bestIdx2;
                vnMatches21[bestIdx2]=i1;
                vMatchedDistance[bestIdx2]=bestDist;
                nmatches++;

                if(mbCheckOrientation)
                {
                    float rot = F1.mvKeysUn[i1].angle-F2.mvKeysUn[bestIdx2].angle;
                    if(rot<0.0)
                        rot+=360.0f;
                    int bin = round(rot*factor);
                    if(bin==360 / HISTO_LENGTH)
                        bin=0;
                    assert(bin>=0 && bin<HISTO_LENGTH);
                    rotHist[bin].push_back(i1);
                }
            }
        }

    }

    if(mbCheckOrientation)
    {
        int ind1=-1;
        int ind2=-1;
        int ind3=-1;

        ComputeThreeMaxima(rotHist,HISTO_LENGTH,ind1,ind2,ind3);

        for(int i=0; i<HISTO_LENGTH; i++)
        {
            if(i==ind1 || i==ind2 || i==ind3)
                continue;
            for(size_t j=0, jend=rotHist[i].size(); j<jend; j++)
            {
                int idx1 = rotHist[i][j];
                if(vnMatches12[idx1]>=0)
                {
                    vnMatches12[idx1]=-1;
                    nmatches--;
                }
            }
        }

    }

    // 用本轮匹配结果更新上一帧特征点位置
    for(size_t i1=0, iend1=vnMatches12.size(); i1<iend1; i1++)
        if(vnMatches12[i1]>=0)
            vbPrevMatched[i1]=F2.mvKeysUn[vnMatches12[i1]].pt;

    return nmatches;
}

int ORBmatcher::SearchByHBST(KeyFrame *pKF1, KeyFrame *pKF2, vector<MapPoint *> &vpMatches12)
{
    if (!pKF1 || pKF1->isBad() || !pKF2 || pKF2->isBad())
        return 0;

    const vector<mcv::KeyPoint> &vKeysUn1 = pKF1->mvKeysUn;
    const vector<MapPoint*> vpMapPoints1 = pKF1->GetMapPointMatches();
    const mcv::Mat &Descriptors1 = pKF1->mDescriptors;

    const vector<mcv::KeyPoint> &vKeysUn2 = pKF2->mvKeysUn;
    const vector<MapPoint*> vpMapPoints2 = pKF2->GetMapPointMatches();
    const mcv::Mat &Descriptors2 = pKF2->mDescriptors;

    vpMatches12 = vector<MapPoint*>(vpMapPoints1.size(), nullptr);
    vector<bool> vbMatched2(vpMapPoints2.size(), false);

    // 每线程独立的旋转直方图，用前 clear
    static thread_local vector<int> rotHist[HISTO_LENGTH];
    static thread_local bool rotHistInit = false;
    if(!rotHistInit){
        for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].reserve(ROT_HIST_RESERVE);
        rotHistInit = true;
    }
    for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].clear();

    const float factor = 1.0f/HISTO_LENGTH;

    if (Descriptors1.empty() || Descriptors2.empty())
        return 0;

    const int nDescriptors1 = Descriptors1.rows;
    const int nDescriptors2 = Descriptors2.rows;

    if (vpMapPoints1.size() < static_cast<size_t>(nDescriptors1) || vpMapPoints2.size() < static_cast<size_t>(nDescriptors2))
        return 0;

    int nmatches = 0;

    std::shared_ptr<HBSTTree> tree1 = pKF1->GetHBSTTree();
    if (!tree1)
        return 0;
    const auto& matchables1 = tree1->matchables();

    // 获取关键帧 pKF2 预构建的特征缓存树
    std::shared_ptr<HBSTTree> tree2 = pKF2->GetHBSTTree();
    if (!tree2)
        return 0;

    // 遍历关键帧 pKF1 的所有特征点
    for (int idx1 = 0; idx1 < nDescriptors1; idx1++) {
        MapPoint* pMP1 = vpMapPoints1[idx1];
        if (!pMP1 || pMP1->isBad())
            continue;

        // 直接从关键帧1预构建的 HBST 树中获取 bitset 描述子
        const HBSTMatchable::Descriptor &desc1 = matchables1[idx1]->descriptor;

        // 使用辅助内联函数遍历查找叶子节点
        const HBSTNode* node_current = FindHBSTLeafNode(tree2.get(), desc1);
        if (!node_current)
            continue;

        const auto& candidates = node_current->getMatchables();

        int bestDist1 = ORB_MAX_DISTANCE;
        int bestIdx2 = -1;
        int bestDist2 = ORB_MAX_DISTANCE;

        for (const auto* candidate : candidates) {
            size_t idx2 = candidate->singleObject();

            MapPoint* pMP2 = vpMapPoints2[idx2];
            if (!pMP2 || pMP2->isBad() || vbMatched2[idx2])
                continue;

            // 直接在 bitset 上通过异或和计数来计算汉明距离
            const int dist = (desc1 ^ candidate->descriptor).count();

            if (dist < bestDist1) {
                bestDist2 = bestDist1;
                bestDist1 = dist;
                bestIdx2 = idx2;
            } else if (dist < bestDist2) {
                bestDist2 = dist;
            }
        }

        if (bestDist1 < TH_LOW) {
            // 尺度一致性检查：若金字塔层级差异过大，增加等效距离
            if (mbCheckOrientation) {
                int scaleKP1 = vKeysUn1[idx1].octave;
                int scaleKP2 = vKeysUn2[bestIdx2].octave;
                float scaleDiff = fabs(static_cast<float>(scaleKP1 - scaleKP2));
                if (scaleDiff > MATCH_SCALE_DIFF_TH) {
                    float effectiveDist = bestDist1 * (1.0f + scaleDiff * MATCH_SCALE_PENALTY);
                    if (effectiveDist > TH_LOW) {
                        continue;
                    }
                    if (static_cast<float>(bestDist1) < mfNNratio * static_cast<float>(bestDist2) * (1.0f + scaleDiff * MATCH_SCALE_RATIO_RELAX)) {
                        vpMatches12[idx1] = vpMapPoints2[bestIdx2];
                        vbMatched2[bestIdx2] = true;
                        float rot = vKeysUn1[idx1].angle - vKeysUn2[bestIdx2].angle;
                        if (rot < 0.0) rot += 360.0f;
                        int bin = round(rot * factor);
                        if (bin == 360 / HISTO_LENGTH) bin = 0;
                        assert(bin >= 0 && bin < HISTO_LENGTH);
                        rotHist[bin].push_back(idx1);
                        nmatches++;
                    }
                } else {
                    if (static_cast<float>(bestDist1) < mfNNratio * static_cast<float>(bestDist2)) {
                        vpMatches12[idx1] = vpMapPoints2[bestIdx2];
                        vbMatched2[bestIdx2] = true;
                        float rot = vKeysUn1[idx1].angle - vKeysUn2[bestIdx2].angle;
                        if (rot < 0.0) rot += 360.0f;
                        int bin = round(rot * factor);
                        if (bin == 360 / HISTO_LENGTH) bin = 0;
                        assert(bin >= 0 && bin < HISTO_LENGTH);
                        rotHist[bin].push_back(idx1);
                        nmatches++;
                    }
                }
            } else {
                if (static_cast<float>(bestDist1) < mfNNratio * static_cast<float>(bestDist2)) {
                    vpMatches12[idx1] = vpMapPoints2[bestIdx2];
                    vbMatched2[bestIdx2] = true;
                    nmatches++;
                }
            }
        }
    }

    if (mbCheckOrientation) {
        // 小样本时跳过旋转直方图过滤
        if (nmatches >= HISTO_LENGTH) {
            int ind1 = -1;
            int ind2 = -1;
            int ind3 = -1;

            ComputeThreeMaxima(rotHist, HISTO_LENGTH, ind1, ind2, ind3);

            for (int i = 0; i < HISTO_LENGTH; i++) {
                if (i == ind1 || i == ind2 || i == ind3)
                    continue;
                for (size_t j = 0, jend = rotHist[i].size(); j < jend; j++) {
                    vpMatches12[rotHist[i][j]] = nullptr;
                    nmatches--;
                }
            }
        }
    }

    return nmatches;
}

int ORBmatcher::SearchForTriangulation(KeyFrame *pKF1, KeyFrame *pKF2, mcv::Mat F12,
                                       vector<pair<size_t, size_t> > &vMatchedPairs, const bool bOnlyStereo)
{
    if (!pKF1 || pKF1->isBad() || !pKF2 || pKF2->isBad())
        return 0;

    // 计算第二幅图像中的像极点
    mcv::Point3f Cw;
    pKF1->GetCameraCenter(Cw);
    float R1w[9];
    pKF1->GetRotation(R1w);

    float R2w[9], t2w[3];
    pKF2->GetRotation(R2w);
    pKF2->GetTranslation(t2w);

    // 两帧的地图点关联各取一次快照
    const vector<MapPoint*> vpMapPoints1 = pKF1->GetMapPointMatches();
    const vector<MapPoint*> vpMapPoints2 = pKF2->GetMapPointMatches();

    // 计算两相机间的相对旋转 R21 = R2w * R1w^T (常数项外提)
    float R21[9];
    for(int r = 0; r < 3; ++r) {
        for(int c = 0; c < 3; ++c) {
            R21[r*3 + c] = R2w[r*3 + 0]*R1w[c*3 + 0] +
                           R2w[r*3 + 1]*R1w[c*3 + 1] +
                           R2w[r*3 + 2]*R1w[c*3 + 2];
        }
    }

    // C2 = R2w*Cw + t2w（标量）
    const float C2x = R2w[0]*Cw.x + R2w[1]*Cw.y + R2w[2]*Cw.z + t2w[0];
    const float C2y = R2w[3]*Cw.x + R2w[4]*Cw.y + R2w[5]*Cw.z + t2w[1];
    const float C2z = R2w[6]*Cw.x + R2w[7]*Cw.y + R2w[8]*Cw.z + t2w[2];
    const bool finiteEpipole = C2z != 0.f && std::isfinite(C2z);
    const float invz = finiteEpipole ? 1.f/C2z : 0.f;
    const float ex = pKF2->fx*C2x*invz+pKF2->cx;
    const float ey = pKF2->fy*C2y*invz+pKF2->cy;

    // 场景中值深度先验，用于约束极线投影线段的搜索包围盒
    float medDepth = pKF1->ComputeSceneMedianDepth(TRIANGULATION_DEPTH_PERCENTILE);
    if(medDepth <= TRACKING_MIN_SCENE_DEPTH) medDepth = 1.0f;
    const float zMin = std::max(TRIANGULATION_DEPTH_MIN_ABS, TRIANGULATION_DEPTH_MIN_RATIO * medDepth);
    const float zMax = std::min(TRIANGULATION_DEPTH_MAX_ABS, TRIANGULATION_DEPTH_MAX_RATIO * medDepth);

    int nmatches=0;
    vector<bool> vbMatched2(pKF2->N,false);
    vector<int> vMatches12(pKF1->N,-1);

    // 每线程独立的旋转直方图，用前 clear
    static thread_local vector<int> rotHist[HISTO_LENGTH];
    static thread_local bool rotHistInit = false;
    if(!rotHistInit){
        for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].reserve(ROT_HIST_RESERVE);
        rotHistInit = true;
    }
    for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].clear();

    const float factor = 1.0f/HISTO_LENGTH; // 与上游一致：实际箱宽 30°，ComputeThreeMaxima 保留 90° 跨度；改为 12° 箱后实机重定位/回环匹配明显变少

    // F12 对整个搜索恒定：九元素一次取出
    const float f00=F12.at<float>(0,0), f01=F12.at<float>(0,1), f02=F12.at<float>(0,2);
    const float f10=F12.at<float>(1,0), f11=F12.at<float>(1,1), f12v=F12.at<float>(1,2);
    const float f20=F12.at<float>(2,0), f21=F12.at<float>(2,1), f22=F12.at<float>(2,2);

    // 逐层阈值表：与逐点计算的表达式相同（极线距离阈值 3.84*sigma2，极点排除半径平方 100*scale）
    const int nLevels2 = pKF2->mnScaleLevels;
    static thread_local std::vector<float> epiThTab, epiDistTab;
    epiThTab.resize(nLevels2);
    epiDistTab.resize(nLevels2);
    float epiThMax = 0.0f;
    for(int o = 0; o < nLevels2; ++o)
    {
        epiThTab[o] = ORB_MATCHER_EPILINE_TH * pKF2->mvLevelSigma2[o];
        epiDistTab[o] = TRIANGULATION_EPIPOLE_DIST_SQ * pKF2->mvScaleFactors[o];
        epiThMax = std::max(epiThMax, epiThTab[o]);
    }

    // 网格列/行的像素范围：关键点按 round 归格，第 i 格覆盖 [(i-0.5)/inv, (i+0.5)/inv)
    const double cellW = 1.0 / (double)pKF2->mfGridElementWidthInv;
    const double cellH = 1.0 / (double)pKF2->mfGridElementHeightInv;
    const bool bHasGrid2 = !pKF2->mGridStart.empty();

    // 遍历关键帧 pKF1 中未关联地图点的特征点
    for (int idx1 = 0; idx1 < pKF1->N; idx1++) {
        MapPoint* pMP1 = vpMapPoints1[idx1];
        if (pMP1)
            continue;

        const bool bStereo1 = false;
        if (bOnlyStereo && !bStereo1)
            continue;
        if (!bHasGrid2)
            continue;

        const mcv::KeyPoint &kp1 = pKF1->mvKeysUn[idx1];

        // 极线系数 [a b c] 仅依赖 kp1 与 F12，在候选循环外计算一次
        const float a = kp1.pt.x*f00+kp1.pt.y*f10+f20;
        const float b = kp1.pt.x*f01+kp1.pt.y*f11+f21;
        const float c = kp1.pt.x*f02+kp1.pt.y*f12v+f22;

        // 极线距离判定的分母只依赖 kp1；为零时任何候选都不通过
        const float den = a*a+b*b;
        if (den == 0)
            continue;

        const uint8_t* d1 = pKF1->mDescriptors.ptr<uint8_t>(idx1);

        // 计算特征射线在相机 2 坐标系下的方向
        const float xn1 = (kp1.pt.x - pKF1->cx) * pKF1->invfx;
        const float yn1 = (kp1.pt.y - pKF1->cy) * pKF1->invfy;
        const float dc2x = R21[0]*xn1 + R21[1]*yn1 + R21[2];
        const float dc2y = R21[3]*xn1 + R21[4]*yn1 + R21[5];
        const float dc2z = R21[6]*xn1 + R21[7]*yn1 + R21[8];

        // 计算极线段在图像 2 上的投影边界
        const float P1z = C2z + zMin * dc2z;
        const float P2z = C2z + zMax * dc2z;

        float uMin, uMax, vMin, vMax;
        if (zMin <= zMax && P1z > 0.05f && P2z > 0.05f) {
            const float u1 = pKF2->fx * (C2x + zMin * dc2x) / P1z + pKF2->cx;
            const float v1 = pKF2->fy * (C2y + zMin * dc2y) / P1z + pKF2->cy;
            const float u2 = pKF2->fx * (C2x + zMax * dc2x) / P2z + pKF2->cx;
            const float v2 = pKF2->fy * (C2y + zMax * dc2y) / P2z + pKF2->cy;

            uMin = std::min(u1, u2) - TRIANGULATION_BBOX_PADDING;
            uMax = std::max(u1, u2) + TRIANGULATION_BBOX_PADDING;
            vMin = std::min(v1, v2) - TRIANGULATION_BBOX_PADDING;
            vMax = std::max(v1, v2) + TRIANGULATION_BBOX_PADDING;
        } else {
            uMin = pKF2->mnMinX;
            uMax = pKF2->mnMaxX;
            vMin = pKF2->mnMinY;
            vMax = pKF2->mnMaxY;
        }

        const int minCellX = std::max(0, (int)floor((uMin - pKF2->mnMinX) * pKF2->mfGridElementWidthInv));
        const int maxCellX = std::min((int)pKF2->mnGridCols - 1, (int)ceil((uMax - pKF2->mnMinX) * pKF2->mfGridElementWidthInv));
        const int minCellY = std::max(0, (int)floor((vMin - pKF2->mnMinY) * pKF2->mfGridElementHeightInv));
        const int maxCellY = std::min((int)pKF2->mnGridRows - 1, (int)ceil((vMax - pKF2->mnMinY) * pKF2->mfGridElementHeightInv));

        if (minCellX > maxCellX || minCellY > maxCellY)
            continue;

        // 极线带：能通过极线距离判定的点满足 |a*x+b*y+c| < sqrt(den*最大阈值)，逐列只访问与该带相交的行区间
        // 带宽外扩 1 像素、行区间再各扩 1 格，覆盖浮点误差；被跳过的格中不可能有通过判定的点，访问顺序不变
        const double bandHalf = std::sqrt((double)den * (double)epiThMax) * 1.001 + 1e-6;
        const double absB = std::fabs((double)b);
        const bool bUseBand = absB > 1e-12 * std::sqrt((double)den);

        int bestDist = INT_MAX;
        int bestDist2 = INT_MAX;
        int bestIdx2 = -1;

        for (int ix = minCellX; ix <= maxCellX; ++ix) {
            int iyLo = minCellY, iyHi = maxCellY;
            if (bUseBand) {
                const double xl = pKF2->mnMinX + (ix - 0.5) * cellW - 1.0;
                const double xh = pKF2->mnMinX + (ix + 0.5) * cellW + 1.0;
                const double yl = (-(double)c - (double)a * xl) / (double)b;
                const double yh = (-(double)c - (double)a * xh) / (double)b;
                const double half = bandHalf / absB + 1.0;
                const double yLow = std::min(yl, yh) - half;
                const double yHigh = std::max(yl, yh) + half;
                const double rLow = (yLow - pKF2->mnMinY) / cellH - 0.5;
                const double rHigh = (yHigh - pKF2->mnMinY) / cellH + 0.5;
                if (rLow > (double)maxCellY + 1.0 || rHigh < (double)minCellY - 1.0)
                    continue;
                if (rLow > (double)minCellY) iyLo = std::max(minCellY, (int)std::floor(rLow) - 1);
                if (rHigh < (double)maxCellY) iyHi = std::min(maxCellY, (int)std::ceil(rHigh) + 1);
            }
            for (int iy = iyLo; iy <= iyHi; ++iy) {
                const int cell = ix*FRAME_GRID_ROWS + iy;
                for (int j = pKF2->mGridStart[cell], jend = pKF2->mGridStart[cell + 1]; j < jend; ++j) {
                    const size_t idx2 = pKF2->mGridIdx[j];

                    if (vpMapPoints2[idx2] || vbMatched2[idx2])
                        continue;

                    const bool bStereo2 = false;
                    if (bOnlyStereo && !bStereo2)
                        continue;

                    const mcv::KeyPoint &kp2 = pKF2->mvKeysUn[idx2];

                if (finiteEpipole && !bStereo1 && !bStereo2) {
                        const float distex = ex - kp2.pt.x;
                        const float distey = ey - kp2.pt.y;
                        if (distex * distex + distey * distey < epiDistTab[kp2.octave])
                            continue;
                    }

                    // 第二幅图像中的极线 l = x1'·F12 = [a b c]
                    const float num = a*kp2.pt.x+b*kp2.pt.y+c;
                    if (!(num*num < den*epiThTab[kp2.octave]))
                        continue;

                    const int dist = DescriptorDistance(d1, pKF2->mDescriptors.ptr<uint8_t>(idx2));

                    if (dist < bestDist) {
                        bestDist2 = bestDist;
                        bestDist = dist;
                        bestIdx2 = idx2;
                    } else if (dist < bestDist2) {
                        bestDist2 = dist;
                    }
                }
            }
        }

        // Keep the historical absolute triangulation gate separate from
        // the genuine second-nearest distance (including singleton matches).
        if (bestIdx2 >= 0 && bestDist <= ORB_MATCHER_TRIANGULATION_MAX_DISTANCE) {
            // 最优/次优比检验（NNRatio）过滤歧义匹配
            if (bestDist2 == INT_MAX || (float)bestDist <= (float)bestDist2 * ORB_MATCHER_NNRATIO_TRIANGULATION) {
                vMatches12[idx1] = bestIdx2;
                vbMatched2[bestIdx2] = true;

                if (mbCheckOrientation) {
                    float rot = kp1.angle - pKF2->mvKeysUn[bestIdx2].angle;
                    if (rot < 0.0f) rot += 360.0f;
                    int bin = round(rot * factor);
                    if (bin == 360 / HISTO_LENGTH) bin = 0;
                    assert(bin >= 0 && bin < HISTO_LENGTH);
                    rotHist[bin].push_back(idx1);
                }
                nmatches++;
            }
        }
    }

    if(mbCheckOrientation)
    {
        int ind1=-1;
        int ind2=-1;
        int ind3=-1;

        ComputeThreeMaxima(rotHist,HISTO_LENGTH,ind1,ind2,ind3);

        for(int i=0; i<HISTO_LENGTH; i++)
        {
            if(i==ind1 || i==ind2 || i==ind3)
                continue;
            for(size_t j=0, jend=rotHist[i].size(); j<jend; j++)
            {
                vMatches12[rotHist[i][j]]=-1;
                nmatches--;
            }
        }
    }

    vMatchedPairs.clear();
    vMatchedPairs.reserve(nmatches);

    for(size_t i=0, iend=vMatches12.size(); i<iend; i++)
    {
        if(vMatches12[i]<0)
            continue;
        vMatchedPairs.push_back(make_pair(i,vMatches12[i]));
    }

    return nmatches;
}

int ORBmatcher::Fuse(KeyFrame *pKF, const vector<MapPoint *> &vpMapPoints, const float th, std::vector<MapPoint*>* vpModifiedMPs)
{
    if (!pKF || pKF->isBad())
        return 0;

    // 读取位姿与相机中心到局部标量
    float Rcw[9], tcw[3];
    pKF->GetRotation(Rcw);
    pKF->GetTranslation(tcw);
    mcv::Point3f Ow;
    pKF->GetCameraCenter(Ow);

    const float &fx = pKF->fx;
    const float &fy = pKF->fy;
    const float &cx = pKF->cx;
    const float &cy = pKF->cy;

    // 位姿与相机中心已提取为标量，循环内直接做 3D 变换
    const float R00 = Rcw[0], R01 = Rcw[1], R02 = Rcw[2];
    const float R10 = Rcw[3], R11 = Rcw[4], R12 = Rcw[5];
    const float R20 = Rcw[6], R21 = Rcw[7], R22 = Rcw[8];
    const float tx = tcw[0], ty = tcw[1], tz = tcw[2];
    const float Ox = Ow.x, Oy = Ow.y, Oz = Ow.z;

    int nFused=0;

    const int nMPs = vpMapPoints.size();

    // 预快照：每点仅加锁读一次位置/法向/描述子并视为常量；isBad 仍在主循环内重检（原子读）
    static thread_local std::vector<FuseItem> s_items;
    s_items.clear();
    s_items.reserve(nMPs);
    for(int i=0; i<nMPs; i++)
    {
        MapPoint* pMP = vpMapPoints[i];
        if(!pMP || pMP->isBad())
            continue;
        FuseItem it;
        it.pMP = pMP;
        float minDistance, maxDistance;
        pMP->GetTrackingSnapshot(it.P, it.N, it.maxDistance, minDistance, maxDistance);
        it.minInv = minDistance * minDistance;
        it.maxInv = maxDistance * maxDistance;
        if(!pMP->GetDescriptor(it.desc))
            continue; // 无描述子的点无法参与融合
        s_items.push_back(it);
    }

    // 半径搜索缓冲
    static thread_local std::vector<size_t> s_vIndices;

    for(size_t itemIdx=0; itemIdx<s_items.size(); ++itemIdx)
    {
        const FuseItem &it = s_items[itemIdx];
        MapPoint* pMP = it.pMP;

        // 快照后重检 isBad
        if(pMP->isBad() || pMP->IsInKeyFrame(pKF))
            continue;

        // 3D 旋转与平移变换
        const float p3DcX = R00*it.P.x + R01*it.P.y + R02*it.P.z + tx;
        const float p3DcY = R10*it.P.x + R11*it.P.y + R12*it.P.z + ty;
        const float p3DcZ = R20*it.P.x + R21*it.P.y + R22*it.P.z + tz;

        // 深度必须为正
        if (!(p3DcZ > 0.f) || !std::isfinite(p3DcZ))
            continue;

        const float invz = 1.0f/p3DcZ;
        const float x = p3DcX*invz;
        const float y = p3DcY*invz;

        const float u = fx*x+cx;
        const float v = fy*y+cy;

        // 点必须在图像内部
        if(!pKF->IsInImage(u,v))
            continue;

        // PO = p3Dw - Ow
        const float POx = it.P.x - Ox;
        const float POy = it.P.y - Oy;
        const float POz = it.P.z - Oz;

        // 用平方距离做范围检查
        const float dist3DSq = POx*POx + POy*POy + POz*POz;

        // 深度必须在图像的尺度金字塔内
        if (!(dist3DSq > 0.f && dist3DSq >= it.minInv && dist3DSq <= it.maxInv))
            continue;

        const float dist3D = sqrt(dist3DSq);

        // 点乘
        const float dotProd = POx*it.N.x + POy*it.N.y + POz*it.N.z;
        if(dotProd < MATCH_VIEW_COS_TH*dist3D)
            continue;

        // PredictScale 内联（用快照的 maxDistance）
        if (pKF->mvScaleFactors.empty()) continue;
        const int nPredictedLevel = MapPoint::PredictScaleFromMaxDist(it.maxDistance, dist3D,
                                      pKF->mvScaleFactors, int(pKF->mvScaleFactors.size()));

        // 在半径内搜索
        const float radius = th*pKF->mvScaleFactors[nPredictedLevel];

        pKF->GetFeaturesInArea(u,v,radius,s_vIndices);

        if(s_vIndices.empty())
            continue;

        // 匹配半径内最相似的关键点
        const uint8_t* dMP = it.desc;

        int bestDist = ORB_MAX_DISTANCE;
        int bestIdx = -1;
        for(vector<size_t>::const_iterator vit=s_vIndices.begin(), vend=s_vIndices.end(); vit!=vend; vit++)
        {
            const size_t idx = *vit;

            const mcv::KeyPoint &kp = pKF->mvKeysUn[idx];

            const int &kpLevel= kp.octave;

            if(kpLevel<nPredictedLevel-1 || kpLevel>nPredictedLevel)
                continue;

            // 单目模式只检查2D重投影误差
            const float &kpx = kp.pt.x;
            const float &kpy = kp.pt.y;
            const float ex = u-kpx;
            const float ey = v-kpy;
            const float e2 = ex*ex+ey*ey;

            if(e2*pKF->mvInvLevelSigma2[kpLevel]>OPTIMIZER_CHI2_TH_2D)
                continue;

            const int dist = DescriptorDistance(dMP, pKF->mDescriptors.ptr<uint8_t>(idx));

            if(dist<bestDist)
            {
                bestDist = dist;
                bestIdx = idx;
            }
        }

        // 已有地图点则替换，否则新增观测
        if(bestDist<=TH_LOW)
        {
            MapPoint* pMPinKF = pKF->GetMapPoint(bestIdx);
            if(pMPinKF)
            {
                if(!pMPinKF->isBad())
                {
                    if(pMPinKF->Observations()>pMP->Observations())
                    {
                        pMP->Replace(pMPinKF);
                        if(vpModifiedMPs) vpModifiedMPs->push_back(pMPinKF);
                    }
                    else
                    {
                        pMPinKF->Replace(pMP);
                        if(vpModifiedMPs) vpModifiedMPs->push_back(pMP);
                    }
                }
            }
            else
            {
                pMP->AddObservation(pKF,bestIdx);
                pKF->AddMapPoint(pMP,bestIdx);
                if(vpModifiedMPs) vpModifiedMPs->push_back(pMP);
            }
            nFused++;
        }
    }

    return nFused;
}

int ORBmatcher::Fuse(KeyFrame *pKF, mcv::Mat Scw, const vector<MapPoint *> &vpPoints, float th, vector<MapPoint *> &vpReplacePoint)
{
    if (!pKF || pKF->isBad())
        return 0;

    // 获取校准参数用于后续投影
    const float &fx = pKF->fx;
    const float &fy = pKF->fy;
    const float &cx = pKF->cx;
    const float &cy = pKF->cy;

    // 分解 Scw
    mcv::Mat sRcw = Scw.rowRange(0,3).colRange(0,3);
    const float scw = sqrt(sRcw.row(0).dot(sRcw.row(0)));
    mcv::Mat Rcw = sRcw/scw;
    mcv::Mat tcw = Scw.rowRange(0,3).col(3)/scw;
    mcv::Mat Ow = -Rcw.t()*tcw;

    const float R00 = Rcw.at<float>(0,0), R01 = Rcw.at<float>(0,1), R02 = Rcw.at<float>(0,2);
    const float R10 = Rcw.at<float>(1,0), R11 = Rcw.at<float>(1,1), R12 = Rcw.at<float>(1,2);
    const float R20 = Rcw.at<float>(2,0), R21 = Rcw.at<float>(2,1), R22 = Rcw.at<float>(2,2);
    const float tx = tcw.at<float>(0), ty = tcw.at<float>(1), tz = tcw.at<float>(2);
    const float Ox = Ow.at<float>(0), Oy = Ow.at<float>(1), Oz = Ow.at<float>(2);

    // 关键帧中已找到的地图点集合
    const MapPointSet spAlreadyFound = pKF->GetMapPoints();

    int nFused=0;

    const int nPoints = vpPoints.size();

    // 对每个候选地图点进行投影和匹配
    for(int iMP=0; iMP<nPoints; iMP++)
    {
        MapPoint* pMP = vpPoints[iMP];

        // 舍弃坏的地图点和已找到的点
        if(pMP->isBad() || spAlreadyFound.count(pMP))
            continue;

        // 获取3D坐标
        mcv::Point3f p3Dw;
        pMP->GetWorldPos(p3Dw);

        // 转换到相机坐标系
        const float p3DcX = R00 * p3Dw.x + R01 * p3Dw.y + R02 * p3Dw.z + tx;
        const float p3DcY = R10 * p3Dw.x + R11 * p3Dw.y + R12 * p3Dw.z + ty;
        const float p3DcZ = R20 * p3Dw.x + R21 * p3Dw.y + R22 * p3Dw.z + tz;

        // 深度必须为正
        if(p3DcZ<0.0f)
            continue;

        // 投影到图像
        const float invz = 1.0f/p3DcZ;
        const float x = p3DcX*invz;
        const float y = p3DcY*invz;

        const float u = fx*x+cx;
        const float v = fy*y+cy;

        // 点必须在图像内部
        if(!pKF->IsInImage(u,v))
            continue;

        // 深度必须在图像的尺度金字塔内
        const float maxDistance = pMP->GetMaxDistanceInvariance();
        const float minDistance = pMP->GetMinDistanceInvariance();

        const float POx = p3Dw.x - Ox;
        const float POy = p3Dw.y - Oy;
        const float POz = p3Dw.z - Oz;
        const float dist3DSq = POx*POx + POy*POy + POz*POz;

        if(dist3DSq < minDistance*minDistance || dist3DSq > maxDistance*maxDistance)
            continue;

        // 观察角度过滤
        mcv::Point3f Pn;
        pMP->GetNormal(Pn);
        const float dotVal = POx*Pn.x + POy*Pn.y + POz*Pn.z;

        // 观察角阈值 0.25，与 MATCH_VIEW_COS_SQ_TH 同值
        if(dotVal < 0.0f || dotVal*dotVal < 0.25f*dist3DSq)
            continue;

        const float dist3D = sqrt(dist3DSq);

        // 计算预测的尺度层级
        const int nPredictedLevel = pMP->PredictScale(dist3D,pKF);

        // 在半径内搜索
        const float radius = th*pKF->mvScaleFactors[nPredictedLevel];

        static thread_local std::vector<size_t> s_vIdxFuse2;
        s_vIdxFuse2.clear();
        pKF->GetFeaturesInArea(u,v,radius,s_vIdxFuse2);

        const vector<size_t>& vIndices = s_vIdxFuse2;
        if(vIndices.empty())
            continue;

        // 匹配半径内最相似的关键点
        uint8_t dMP[ORB_DESC_COLS];
        pMP->GetDescriptor(dMP);

        int bestDist = INT_MAX;
        int bestIdx = -1;
        for(vector<size_t>::const_iterator vit=vIndices.begin(); vit!=vIndices.end(); vit++)
        {
            const size_t idx = *vit;
            const int &kpLevel = pKF->mvKeysUn[idx].octave;

            if(kpLevel<nPredictedLevel-1 || kpLevel>nPredictedLevel)
                continue;

            int dist = DescriptorDistance(dMP, pKF->mDescriptors.ptr<uint8_t>(idx));

            if(dist<bestDist)
            {
                bestDist = dist;
                bestIdx = idx;
            }
        }

        // 已有地图点则替换，否则新增观测
        if(bestDist<=TH_LOW)
        {
            MapPoint* pMPinKF = pKF->GetMapPoint(bestIdx);
            if(pMPinKF)
            {
                if(!pMPinKF->isBad())
                    vpReplacePoint[iMP] = pMPinKF;
            }
            else
            {
                pMP->AddObservation(pKF,bestIdx);
                pKF->AddMapPoint(pMP,bestIdx);
            }
            nFused++;
        }
    }

    return nFused;
}

int ORBmatcher::SearchBySim3(KeyFrame *pKF1, KeyFrame *pKF2, vector<MapPoint*> &vpMatches12,
                             const float &s12, const mcv::Mat &R12, const mcv::Mat &t12, const float th)
{
    if (!pKF1 || pKF1->isBad() || !pKF2 || pKF2->isBad())
        return 0;

    const float &fx = pKF1->fx;
    const float &fy = pKF1->fy;
    const float &cx = pKF1->cx;
    const float &cy = pKF1->cy;

    // 世界坐标系到相机1
    float R1w[9], t1w[3];
    pKF1->GetRotation(R1w);
    pKF1->GetTranslation(t1w);

    // 世界坐标系到相机2
    float R2w[9], t2w[3];
    pKF2->GetRotation(R2w);
    pKF2->GetTranslation(t2w);

    // 相机间的变换
    mcv::Mat sR12 = s12*R12;
    mcv::Mat sR21 = (1.0/s12)*R12.t();
    mcv::Mat t21 = -sR21*t12;

    const vector<MapPoint*> vpMapPoints1 = pKF1->GetMapPointMatches();
    const int N1 = vpMapPoints1.size();

    const vector<MapPoint*> vpMapPoints2 = pKF2->GetMapPointMatches();
    const int N2 = vpMapPoints2.size();

    vector<bool> vbAlreadyMatched1(N1,false);
    vector<bool> vbAlreadyMatched2(N2,false);

    for(int i=0; i<N1; i++)
    {
        MapPoint* pMP = vpMatches12[i];
        if(pMP)
        {
            vbAlreadyMatched1[i]=true;
            int idx2 = pMP->GetIndexInKeyFrame(pKF2);
            if(idx2>=0 && idx2<N2)
                vbAlreadyMatched2[idx2]=true;
        }
    }

    vector<int> vnMatch1(N1,-1);
    vector<int> vnMatch2(N2,-1);

    const float R1w00 = R1w[0], R1w01 = R1w[1], R1w02 = R1w[2];
    const float R1w10 = R1w[3], R1w11 = R1w[4], R1w12 = R1w[5];
    const float R1w20 = R1w[6], R1w21 = R1w[7], R1w22 = R1w[8];
    const float t1wX = t1w[0], t1wY = t1w[1], t1wZ = t1w[2];

    const float sR21_00 = sR21.at<float>(0,0), sR21_01 = sR21.at<float>(0,1), sR21_02 = sR21.at<float>(0,2);
    const float sR21_10 = sR21.at<float>(1,0), sR21_11 = sR21.at<float>(1,1), sR21_12 = sR21.at<float>(1,2);
    const float sR21_20 = sR21.at<float>(2,0), sR21_21 = sR21.at<float>(2,1), sR21_22 = sR21.at<float>(2,2);
    const float t21X = t21.at<float>(0), t21Y = t21.at<float>(1), t21Z = t21.at<float>(2);

    // 从 KF1 变换到 KF2 并搜索
    for(int i1=0; i1<N1; i1++)
    {
        MapPoint* pMP = vpMapPoints1[i1];

        if(!pMP || vbAlreadyMatched1[i1])
            continue;

        if(pMP->isBad())
            continue;

        // 获取3D坐标
        mcv::Point3f p3Dw;
        pMP->GetWorldPos(p3Dw);

        // 标量乘加完成连续的三维空间变换 (R1w -> sR21)
        const float p3Dc1X = R1w00*p3Dw.x + R1w01*p3Dw.y + R1w02*p3Dw.z + t1wX;
        const float p3Dc1Y = R1w10*p3Dw.x + R1w11*p3Dw.y + R1w12*p3Dw.z + t1wY;
        const float p3Dc1Z = R1w20*p3Dw.x + R1w21*p3Dw.y + R1w22*p3Dw.z + t1wZ;

        const float p3Dc2X = sR21_00*p3Dc1X + sR21_01*p3Dc1Y + sR21_02*p3Dc1Z + t21X;
        const float p3Dc2Y = sR21_10*p3Dc1X + sR21_11*p3Dc1Y + sR21_12*p3Dc1Z + t21Y;
        const float p3Dc2Z = sR21_20*p3Dc1X + sR21_21*p3Dc1Y + sR21_22*p3Dc1Z + t21Z;

        // 深度必须为正
        if(p3Dc2Z<0.0f)
            continue;

        const float invz = 1.0f/p3Dc2Z;
        const float x = p3Dc2X*invz;
        const float y = p3Dc2Y*invz;

        const float u = fx*x+cx;
        const float v = fy*y+cy;

        // 点必须在图像内部
        if(!pKF2->IsInImage(u,v))
            continue;

        const float maxDistance = pMP->GetMaxDistanceInvariance();
        const float minDistance = pMP->GetMinDistanceInvariance();

        // 用平方距离做范围检查
        const float dist3DSq = p3Dc2X*p3Dc2X + p3Dc2Y*p3Dc2Y + p3Dc2Z*p3Dc2Z;
        const float maxDistSq = maxDistance * maxDistance;
        const float minDistSq = minDistance * minDistance;

        // 深度必须在尺度不变区域内
        if(dist3DSq < minDistSq || dist3DSq > maxDistSq)
            continue;

        const float dist3D = sqrt(dist3DSq);

        // 计算预测的八度
        const int nPredictedLevel = pMP->PredictScale(dist3D,pKF2);

        // 在半径内搜索
        const float radius = th*pKF2->mvScaleFactors[nPredictedLevel];

        static thread_local std::vector<size_t> s_vIdx1;
        s_vIdx1.clear();
        pKF2->GetFeaturesInArea(u,v,radius,s_vIdx1);

        const vector<size_t>& vIndices = s_vIdx1;
        if(vIndices.empty())
            continue;

        // 匹配半径内最相似的关键点
        uint8_t dMP[ORB_DESC_COLS];
        pMP->GetDescriptor(dMP);

        int bestDist = INT_MAX;
        int bestIdx = -1;
        for(vector<size_t>::const_iterator vit=vIndices.begin(), vend=vIndices.end(); vit!=vend; vit++)
        {
            const size_t idx = *vit;

            const mcv::KeyPoint &kp = pKF2->mvKeysUn[idx];

            if(kp.octave<nPredictedLevel-1 || kp.octave>nPredictedLevel)
                continue;

            const int dist = DescriptorDistance(dMP, pKF2->mDescriptors.ptr<uint8_t>(idx));

            if(dist<bestDist)
            {
                bestDist = dist;
                bestIdx = idx;
            }
        }

        if(bestDist<=TH_HIGH)
        {
            vnMatch1[i1]=bestIdx;
        }
    }

    const float R2w00 = R2w[0], R2w01 = R2w[1], R2w02 = R2w[2];
    const float R2w10 = R2w[3], R2w11 = R2w[4], R2w12 = R2w[5];
    const float R2w20 = R2w[6], R2w21 = R2w[7], R2w22 = R2w[8];
    const float t2wX = t2w[0], t2wY = t2w[1], t2wZ = t2w[2];

    const float sR12_00 = sR12.at<float>(0,0), sR12_01 = sR12.at<float>(0,1), sR12_02 = sR12.at<float>(0,2);
    const float sR12_10 = sR12.at<float>(1,0), sR12_11 = sR12.at<float>(1,1), sR12_12 = sR12.at<float>(1,2);
    const float sR12_20 = sR12.at<float>(2,0), sR12_21 = sR12.at<float>(2,1), sR12_22 = sR12.at<float>(2,2);
    const float t12X = t12.at<float>(0), t12Y = t12.at<float>(1), t12Z = t12.at<float>(2);

    // 从 KF2 变换到 KF1 并搜索
    for(int i2=0; i2<N2; i2++)
    {
        MapPoint* pMP = vpMapPoints2[i2];

        if(!pMP || vbAlreadyMatched2[i2])
            continue;

        if(pMP->isBad())
            continue;

        // 获取3D坐标
        mcv::Point3f p3Dw;
        pMP->GetWorldPos(p3Dw);

        // 标量乘加完成连续的三维空间变换 (R2w -> sR12)
        const float p3Dc2X = R2w00*p3Dw.x + R2w01*p3Dw.y + R2w02*p3Dw.z + t2wX;
        const float p3Dc2Y = R2w10*p3Dw.x + R2w11*p3Dw.y + R2w12*p3Dw.z + t2wY;
        const float p3Dc2Z = R2w20*p3Dw.x + R2w21*p3Dw.y + R2w22*p3Dw.z + t2wZ;

        const float p3Dc1X = sR12_00*p3Dc2X + sR12_01*p3Dc2Y + sR12_02*p3Dc2Z + t12X;
        const float p3Dc1Y = sR12_10*p3Dc2X + sR12_11*p3Dc2Y + sR12_12*p3Dc2Z + t12Y;
        const float p3Dc1Z = sR12_20*p3Dc2X + sR12_21*p3Dc2Y + sR12_22*p3Dc2Z + t12Z;

        // 深度必须为正
        if(p3Dc1Z<0.0f)
            continue;

        const float invz = 1.0f/p3Dc1Z;
        const float x = p3Dc1X*invz;
        const float y = p3Dc1Y*invz;

        const float u = fx*x+cx;
        const float v = fy*y+cy;

        // 点必须在图像内部
        if(!pKF1->IsInImage(u,v))
            continue;

        const float maxDistance = pMP->GetMaxDistanceInvariance();
        const float minDistance = pMP->GetMinDistanceInvariance();

        // 用平方距离做范围检查
        const float dist3DSq = p3Dc1X*p3Dc1X + p3Dc1Y*p3Dc1Y + p3Dc1Z*p3Dc1Z;
        const float maxDistSq = maxDistance * maxDistance;
        const float minDistSq = minDistance * minDistance;

        // 深度必须在图像的尺度金字塔内
        if(dist3DSq < minDistSq || dist3DSq > maxDistSq)
            continue;

        const float dist3D = sqrt(dist3DSq);

        // 计算预测的八度
        const int nPredictedLevel = pMP->PredictScale(dist3D,pKF1);

        // 在 2.5*sigma(尺度层级) 半径内搜索
        const float radius = th*pKF1->mvScaleFactors[nPredictedLevel];

        static thread_local std::vector<size_t> s_vIdx2;
        s_vIdx2.clear();
        pKF1->GetFeaturesInArea(u,v,radius,s_vIdx2);

        const vector<size_t>& vIndices = s_vIdx2;
        if(vIndices.empty())
            continue;

        // 匹配半径内最相似的关键点
        uint8_t dMP[ORB_DESC_COLS];
        pMP->GetDescriptor(dMP);

        int bestDist = INT_MAX;
        int bestIdx = -1;
        for(vector<size_t>::const_iterator vit=vIndices.begin(), vend=vIndices.end(); vit!=vend; vit++)
        {
            const size_t idx = *vit;

            const mcv::KeyPoint &kp = pKF1->mvKeysUn[idx];

            if(kp.octave<nPredictedLevel-1 || kp.octave>nPredictedLevel)
                continue;

            const int dist = DescriptorDistance(dMP, pKF1->mDescriptors.ptr<uint8_t>(idx));

            if(dist<bestDist)
            {
                bestDist = dist;
                bestIdx = idx;
            }
        }

        if(bestDist<=TH_HIGH)
        {
            vnMatch2[i2]=bestIdx;
        }
    }

    // 检查一致性
    int nFound = 0;

    for(int i1=0; i1<N1; i1++)
    {
        int idx2 = vnMatch1[i1];

        if(idx2>=0)
        {
            int idx1 = vnMatch2[idx2];
            if(idx1==i1)
            {
                vpMatches12[i1] = vpMapPoints2[idx2];
                nFound++;
            }
        }
    }

    return nFound;
}

int ORBmatcher::SearchByProjection(Frame &CurrentFrame, const Frame &LastFrame, const float th, const bool bMono)
{
    int nmatches = 0;

    // 每线程独立的旋转直方图，用前 clear
    static thread_local vector<int> rotHist[HISTO_LENGTH];
    static thread_local bool rotHistInit = false;
    if(!rotHistInit){
        for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].reserve(ROT_HIST_RESERVE);
        rotHistInit = true;
    }
    for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].clear();
    const float factor = 1.0f/HISTO_LENGTH; // 与上游一致：实际箱宽 30°，ComputeThreeMaxima 保留 90° 跨度；改为 12° 箱后实机重定位/回环匹配明显变少

    const mcv::Mat Rcw = CurrentFrame.mTcw.rowRange(0,3).colRange(0,3);
    const mcv::Mat tcw = CurrentFrame.mTcw.rowRange(0,3).col(3);

    const float R00 = Rcw.at<float>(0,0), R01 = Rcw.at<float>(0,1), R02 = Rcw.at<float>(0,2);
    const float R10 = Rcw.at<float>(1,0), R11 = Rcw.at<float>(1,1), R12 = Rcw.at<float>(1,2);
    const float R20 = Rcw.at<float>(2,0), R21 = Rcw.at<float>(2,1), R22 = Rcw.at<float>(2,2);
    const float tx = tcw.at<float>(0), ty = tcw.at<float>(1), tz = tcw.at<float>(2);

    const mcv::Mat twc = -Rcw.t()*tcw;

    const mcv::Mat Rlw = LastFrame.mTcw.rowRange(0,3).colRange(0,3);
    const mcv::Mat tlw = LastFrame.mTcw.rowRange(0,3).col(3);

    const mcv::Mat tlc = Rlw*twc+tlw;

    const bool bForward = tlc.at<float>(2)>CurrentFrame.mb && !bMono;
    const bool bBackward = -tlc.at<float>(2)>CurrentFrame.mb && !bMono;

    for(int i=0; i<LastFrame.N; i++)
    {
        MapPoint* pMP = LastFrame.mvpMapPoints[i];

        if(pMP)
        {
            if(!LastFrame.mvbOutlier[i])
            {
                // 投影
                mcv::Point3f x3Dw;
                pMP->GetWorldPos(x3Dw);
                const float xc = R00*x3Dw.x + R01*x3Dw.y + R02*x3Dw.z + tx;
                const float yc = R10*x3Dw.x + R11*x3Dw.y + R12*x3Dw.z + ty;
                const float zc = R20*x3Dw.x + R21*x3Dw.y + R22*x3Dw.z + tz;

                if(zc<=0.0f)
                    continue;

                const float invzc = 1.0f/zc;

                float u = CurrentFrame.fx*xc*invzc+CurrentFrame.cx;
                float v = CurrentFrame.fy*yc*invzc+CurrentFrame.cy;

                if(u<CurrentFrame.mnMinX || u>CurrentFrame.mnMaxX)
                    continue;
                if(v<CurrentFrame.mnMinY || v>CurrentFrame.mnMaxY)
                    continue;

                int nLastOctave = LastFrame.mvKeys[i].octave;

                // 在窗口中搜索。尺寸取决于尺度
                float radius = th*CurrentFrame.mvScaleFactors[nLastOctave];

                static thread_local std::vector<size_t> s_vIndices2;
                s_vIndices2.clear();

                if(bForward)
                    CurrentFrame.GetFeaturesInArea(u,v, radius, s_vIndices2, nLastOctave);
                else if(bBackward)
                    CurrentFrame.GetFeaturesInArea(u,v, radius, s_vIndices2, 0, nLastOctave);
                else
                    CurrentFrame.GetFeaturesInArea(u,v, radius, s_vIndices2, nLastOctave-1, nLastOctave+1);

                const vector<size_t>& vIndices2 = s_vIndices2;
                if(vIndices2.empty())
                    continue;

                // 读取该点描述子；没有描述子的点不能用全零描述子参与匹配
                uint8_t dMP[ORB_DESC_COLS];
                if(!pMP->GetDescriptor(dMP))
                    continue;

                int bestDist = ORB_MAX_DISTANCE;
                int bestIdx2 = -1;

                for(vector<size_t>::const_iterator vit=vIndices2.begin(), vend=vIndices2.end(); vit!=vend; vit++)
                {
                    const size_t i2 = *vit;

                    // 已被前面的地图点匹配上的关键点跳过（与上游一致）：否则后来的点覆盖先前匹配、nmatches 重复计数，同一个 bestIdx2 被压入两次旋转直方图
                    if(CurrentFrame.mvpMapPoints[i2])
                        if(CurrentFrame.mvpMapPoints[i2]->Observations()>0)
                            continue;

                    const int dist = DescriptorDistance(dMP, CurrentFrame.mDescriptors.ptr<uint8_t>(i2));

                    if(dist<bestDist)
                    {
                        bestDist=dist;
                        bestIdx2=i2;
                    }
                }

                if(bestDist<=TH_HIGH)
                {
                    CurrentFrame.mvpMapPoints[bestIdx2]=pMP;
                    nmatches++;

                    if(mbCheckOrientation)
                    {
                        float rot = LastFrame.mvKeysUn[i].angle-CurrentFrame.mvKeysUn[bestIdx2].angle;
                        if(rot<0.0)
                            rot+=360.0f;
                        int bin = round(rot*factor);
                        if(bin==360 / HISTO_LENGTH)
                            bin=0;
                        assert(bin>=0 && bin<HISTO_LENGTH);
                        rotHist[bin].push_back(bestIdx2);
                    }
                }
            }
        }
    }

    // 应用旋转一致性
    if(mbCheckOrientation)
    {
        int ind1=-1;
        int ind2=-1;
        int ind3=-1;

        ComputeThreeMaxima(rotHist,HISTO_LENGTH,ind1,ind2,ind3);

        for(int i=0; i<HISTO_LENGTH; i++)
        {
            if(i!=ind1 && i!=ind2 && i!=ind3)
            {
                for(size_t j=0, jend=rotHist[i].size(); j<jend; j++)
                {
                    CurrentFrame.mvpMapPoints[rotHist[i][j]]=nullptr;
                    nmatches--;
                }
            }
        }
    }

    return nmatches;
}

int ORBmatcher::SearchByProjection(Frame &CurrentFrame, KeyFrame *pKF, const MapPointSet &sAlreadyFound, const float th , const int ORBdist)
{
    int nmatches = 0;

    const mcv::Mat Rcw = CurrentFrame.mTcw.rowRange(0,3).colRange(0,3);
    const mcv::Mat tcw = CurrentFrame.mTcw.rowRange(0,3).col(3);
    const mcv::Mat Ow = -Rcw.t()*tcw;

    const float R00 = Rcw.at<float>(0,0), R01 = Rcw.at<float>(0,1), R02 = Rcw.at<float>(0,2);
    const float R10 = Rcw.at<float>(1,0), R11 = Rcw.at<float>(1,1), R12 = Rcw.at<float>(1,2);
    const float R20 = Rcw.at<float>(2,0), R21 = Rcw.at<float>(2,1), R22 = Rcw.at<float>(2,2);
    const float tx = tcw.at<float>(0), ty = tcw.at<float>(1), tz = tcw.at<float>(2);
    const float Ox = Ow.at<float>(0), Oy = Ow.at<float>(1), Oz = Ow.at<float>(2);

    // 每线程独立的旋转直方图，用前 clear
    static thread_local vector<int> rotHist[HISTO_LENGTH];
    static thread_local bool rotHistInit = false;
    if(!rotHistInit){
        for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].reserve(ROT_HIST_RESERVE);
        rotHistInit = true;
    }
    for(int i=0;i<HISTO_LENGTH;i++) rotHist[i].clear();
    const float factor = 1.0f/HISTO_LENGTH; // 与上游一致：实际箱宽 30°，ComputeThreeMaxima 保留 90° 跨度；改为 12° 箱后实机重定位/回环匹配明显变少

    const vector<MapPoint*> vpMPs = pKF->GetMapPointMatches();

    for(size_t i=0, iend=vpMPs.size(); i<iend; i++)
    {
        MapPoint* pMP = vpMPs[i];

        if(pMP)
        {
            if(!pMP->isBad() && !sAlreadyFound.count(pMP))
            {
                // 投影
                mcv::Point3f x3Dw;
                pMP->GetWorldPos(x3Dw);
                const float xc = R00*x3Dw.x + R01*x3Dw.y + R02*x3Dw.z + tx;
                const float yc = R10*x3Dw.x + R11*x3Dw.y + R12*x3Dw.z + ty;
                const float zc = R20*x3Dw.x + R21*x3Dw.y + R22*x3Dw.z + tz;

                if(zc<=0.0f)
                    continue;

                const float invzc = 1.0f/zc;
                const float u = CurrentFrame.fx*xc*invzc+CurrentFrame.cx;
                const float v = CurrentFrame.fy*yc*invzc+CurrentFrame.cy;

                if(u<CurrentFrame.mnMinX || u>CurrentFrame.mnMaxX)
                    continue;
                if(v<CurrentFrame.mnMinY || v>CurrentFrame.mnMaxY)
                    continue;

                // 计算预测的尺度层级
                const float POx = x3Dw.x - Ox;
                const float POy = x3Dw.y - Oy;
                const float POz = x3Dw.z - Oz;
                const float dist3DSq = POx*POx + POy*POy + POz*POz;

                const float maxDistance = pMP->GetMaxDistanceInvariance();
                const float minDistance = pMP->GetMinDistanceInvariance();
                const float maxDistSq = maxDistance * maxDistance;
                const float minDistSq = minDistance * minDistance;

                // 深度必须在图像的尺度金字塔内
                if(dist3DSq < minDistSq || dist3DSq > maxDistSq)
                    continue;

                // 只在需要时计算实际距离
                float dist3D = sqrt(dist3DSq);

                int nPredictedLevel = pMP->PredictScale(dist3D,&CurrentFrame);

                // 在窗口中搜索
                const float radius = th*CurrentFrame.mvScaleFactors[nPredictedLevel];

                static thread_local std::vector<size_t> s_vIdx3;
                s_vIdx3.clear();
                CurrentFrame.GetFeaturesInArea(u, v, radius, s_vIdx3, nPredictedLevel-1, nPredictedLevel+1);

                const vector<size_t>& vIndices2 = s_vIdx3;
                if(vIndices2.empty())
                    continue;

                // 读取该点描述子
                uint8_t dMP[ORB_DESC_COLS];
                pMP->GetDescriptor(dMP);

                int bestDist = ORB_MAX_DISTANCE;
                int bestIdx2 = -1;

                for(vector<size_t>::const_iterator vit=vIndices2.begin(); vit!=vIndices2.end(); vit++)
                {
                    const size_t i2 = *vit;
                    if(CurrentFrame.mvpMapPoints[i2])
                        continue;

                    const int dist = DescriptorDistance(dMP, CurrentFrame.mDescriptors.ptr<uint8_t>(i2));

                    if(dist<bestDist)
                    {
                        bestDist=dist;
                        bestIdx2=i2;
                    }
                }

                if(bestDist<=ORBdist)
                {
                    CurrentFrame.mvpMapPoints[bestIdx2]=pMP;
                    nmatches++;

                    if(mbCheckOrientation)
                    {
                        float rot = pKF->mvKeysUn[i].angle-CurrentFrame.mvKeysUn[bestIdx2].angle;
                        if(rot<0.0)
                            rot+=360.0f;
                        int bin = round(rot*factor);
                        if(bin==360 / HISTO_LENGTH)
                            bin=0;
                        assert(bin>=0 && bin<HISTO_LENGTH);
                        rotHist[bin].push_back(bestIdx2);
                    }
                }

            }
        }
    }

    if(mbCheckOrientation)
    {
        int ind1=-1;
        int ind2=-1;
        int ind3=-1;

        ComputeThreeMaxima(rotHist,HISTO_LENGTH,ind1,ind2,ind3);

        for(int i=0; i<HISTO_LENGTH; i++)
        {
            if(i!=ind1 && i!=ind2 && i!=ind3)
            {
                for(size_t j=0, jend=rotHist[i].size(); j<jend; j++)
                {
                    CurrentFrame.mvpMapPoints[rotHist[i][j]]=nullptr;
                    nmatches--;
                }
            }
        }
    }

    return nmatches;
}

void ORBmatcher::ComputeThreeMaxima(vector<int>* histo, const int L, int &ind1, int &ind2, int &ind3)
{
    int max1=0;
    int max2=0;
    int max3=0;

    for(int i=0; i<L; i++)
    {
        const int s = histo[i].size();
        if(s>max1)
        {
            max3=max2;
            max2=max1;
            max1=s;
            ind3=ind2;
            ind2=ind1;
            ind1=i;
        }
        else if(s>max2)
        {
            max3=max2;
            max2=s;
            ind3=ind2;
            ind2=i;
        }
        else if(s>max3)
        {
            max3=s;
            ind3=i;
        }
    }

    if(max2*ROT_HIST_DOMINANT_FACTOR < max1)
    {
        ind2=-1;
        ind3=-1;
    }
    else if(max3*ROT_HIST_DOMINANT_FACTOR < max1)
    {
        ind3=-1;
    }
}

// 64 位 popcount：GCC/Clang 用 __builtin_popcountll，MSVC 用 __popcnt64。
static inline int PopCount64(uint64_t x)
{
#if defined(_MSC_VER)
    return static_cast<int>(__popcnt64(x));
#else
    return __builtin_popcountll(x);
#endif
}

// ORB 描述子汉明距离 (32 字节)
int ORBmatcher::DescriptorDistance(const uint8_t* pa, const uint8_t* pb)
{
    // memcpy 读入：调用方缓冲不保证 8 字节对齐，编译器生成与直接读取相同的加载指令
    uint64_t a64[4], b64[4];
    memcpy(a64, pa, sizeof(a64));
    memcpy(b64, pb, sizeof(b64));
    return PopCount64(a64[0] ^ b64[0]) +
           PopCount64(a64[1] ^ b64[1]) +
           PopCount64(a64[2] ^ b64[2]) +
           PopCount64(a64[3] ^ b64[3]);
}

} // namespace ORB_SLAM2