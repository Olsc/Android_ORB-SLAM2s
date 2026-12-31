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
#include "MapPoint.h"
#include "ORBmatcher.h"
#include <algorithm>
#include <climits>
#include <mutex>

namespace ORB_SLAM2
{

long unsigned int MapPoint::nNextId=0;

MapPoint::MapPoint(const mcv::Mat &Pos, KeyFrame *pRefKF, Map* pMap):
    mnFirstKFid(pRefKF->mnId), mnFirstFrame(pRefKF->mnFrameId), nObs(0), mnTrackReferenceForFrame(0),
    mnLastFrameSeen(0), mnBALocalForKF(0), mnFuseCandidateForKF(0), mnLoopPointForKF(0), mnCorrectedByKF(0),
    mnCorrectedReference(0), mnBAGlobalForKF(0), mpRefKF(pRefKF), mnVisible(1), mnFound(1), mbBad(false),
    mpReplaced(nullptr), mfMinDistance(0), mfMaxDistance(0), mpMap(pMap)
{
    Pos.copyTo(mWorldPos);
    mNormalVector = mcv::Mat::zeros(3,1,MCV_32F);

    // 地图点可能由 Tracking 与 Local Mapping 并发创建
    std::unique_lock<std::mutex> lock(mpMap->mMutexPointCreation);
    mnId=nNextId++;
}

MapPoint::MapPoint(const mcv::Mat &Pos, Map* pMap, Frame* pFrame, const int &idxF):
    mnFirstKFid(-1), mnFirstFrame(pFrame->mnId), nObs(0), mnTrackReferenceForFrame(0), mnLastFrameSeen(0),
    mnBALocalForKF(0), mnFuseCandidateForKF(0),mnLoopPointForKF(0), mnCorrectedByKF(0),
    mnCorrectedReference(0), mnBAGlobalForKF(0), mpRefKF(nullptr), mnVisible(1),
    mnFound(1), mbBad(false), mpReplaced(nullptr), mpMap(pMap)
{
    Pos.copyTo(mWorldPos);
    // 读取相机中心，PC = Pos - Ow 逐分量计算
    mcv::Point3f Ow;
    pFrame->GetCameraCenter(Ow);

    // 内联计算距离和法向量归一化
    const float pcx = Pos.at<float>(0) - Ow.x;
    const float pcy = Pos.at<float>(1) - Ow.y;
    const float pcz = Pos.at<float>(2) - Ow.z;
    const float distSq = pcx*pcx + pcy*pcy + pcz*pcz;
    const float dist = sqrt(distSq);
    const float invDist = (dist > 1e-10f) ? (1.0f / dist) : 0.0f;

    mNormalVector = (mcv::Mat_<float>(3,1) << pcx * invDist, pcy * invDist, pcz * invDist);

    const int level = pFrame->mvKeysUn[idxF].octave;
    const float levelScaleFactor =  pFrame->mvScaleFactors[level];
    const int nLevels = pFrame->mnScaleLevels;

    mfMaxDistance = dist*levelScaleFactor;
    mfMinDistance = mfMaxDistance/pFrame->mvScaleFactors[nLevels-1];

    // 描述子以 shared_ptr + 原子读方式存储
    std::atomic_store(&mDescriptor, std::make_shared<const mcv::Mat>(pFrame->mDescriptors.row(idxF).clone()));
    mfMinDistInvariance.store(MAPPOINT_MIN_DIST_INVARIANCE_FACTOR*mfMinDistance, std::memory_order_relaxed);
    mfMaxDistInvariance.store(MAPPOINT_MAX_DIST_INVARIANCE_FACTOR*mfMaxDistance, std::memory_order_relaxed);

    // 地图点可能由 Tracking 与 Local Mapping 并发创建
    unique_lock<mutex> lock(mpMap->mMutexPointCreation);
    mnId=nNextId++;
}

MapPoint::MapPoint(const mcv::Mat &Pos, Map* pMap):
    mnFirstKFid(-1), mnFirstFrame(-1), nObs(0), mnTrackReferenceForFrame(0), mnLastFrameSeen(0),
    mnBALocalForKF(0), mnFuseCandidateForKF(0),mnLoopPointForKF(0), mnCorrectedByKF(0),
    mnCorrectedReference(0), mnBAGlobalForKF(0), mpRefKF(nullptr), mnVisible(1),
    mnFound(1), mbBad(false), mpReplaced(nullptr), mpMap(pMap)
{
    Pos.copyTo(mWorldPos);
    // 默认法向，供视锥角度检查使用
    mNormalVector = (mcv::Mat_<float>(3,1) << 0,0,1);
    // 给予宽松的尺度范围，保证视野检查可通过
    mfMinDistance = MAPPOINT_DEFAULT_MIN_DIST;
    mfMaxDistance = MAPPOINT_DEFAULT_MAX_DIST;
    mfMinDistInvariance.store(MAPPOINT_MIN_DIST_INVARIANCE_FACTOR*mfMinDistance, std::memory_order_relaxed);
    mfMaxDistInvariance.store(MAPPOINT_MAX_DIST_INVARIANCE_FACTOR*mfMaxDistance, std::memory_order_relaxed);

    unique_lock<mutex> lock(mpMap->mMutexPointCreation);
    mnId=nNextId++;
}

void MapPoint::SetWorldPos(const mcv::Mat &Pos)
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    Pos.copyTo(mWorldPos);
}

void MapPoint::SetWorldPos(const mcv::Point3f &pos)
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    if (mWorldPos.empty() || mWorldPos.rows != 3 || mWorldPos.cols != 1) {
        mWorldPos = mcv::Mat(3, 1, MCV_32F);
    }
    mWorldPos.at<float>(0) = pos.x;
    mWorldPos.at<float>(1) = pos.y;
    mWorldPos.at<float>(2) = pos.z;
}

mcv::Mat MapPoint::GetWorldPos()
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    return mWorldPos.clone();
}

void MapPoint::GetWorldPos(mcv::Point3f& out)
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    out.x = mWorldPos.at<float>(0);
    out.y = mWorldPos.at<float>(1);
    out.z = mWorldPos.at<float>(2);
}

mcv::Mat MapPoint::GetNormal()
{
    unique_lock<mutex> lock(mMutexPos);
    return mNormalVector.clone();
}

void MapPoint::GetNormal(mcv::Point3f& out)
{
    std::unique_lock<std::mutex> lock(mMutexPos);
    out.x = mNormalVector.at<float>(0);
    out.y = mNormalVector.at<float>(1);
    out.z = mNormalVector.at<float>(2);
}

KeyFrame* MapPoint::GetReferenceKeyFrame()
{
    unique_lock<mutex> lock(mMutexFeatures);
    return mpRefKF;
}

void MapPoint::AddObservation(KeyFrame* pKF, size_t idx)
{
    unique_lock<mutex> lock(mMutexFeatures);
    if(mObservations.count(pKF))
        return;
    mObservations[pKF]=idx;

        nObs++;

    // 如果还没有参考关键帧，使用首次观测的关键帧作为参考
    if(mpRefKF==nullptr) mpRefKF = pKF;
}

void MapPoint::DetachLoadedObservations()
{
    KeyFrameMap<size_t> old;
    {
        unique_lock<mutex> lock(mMutexFeatures);
        if (!mbFromLoadedMap) return;
        old.swap(mObservations);
        nObs = 0;
        mpRefKF = nullptr;
    }
    for (const auto& obs : old) {
        if (obs.first->GetMapPoint(obs.second) == this)
            obs.first->EraseMapPointMatch(obs.second);
    }
}

void MapPoint::EraseObservation(KeyFrame* pKF)
{
    bool bBad=false;
    {
        unique_lock<mutex> lock(mMutexFeatures);
        if(mObservations.count(pKF))
        {
            nObs--;

            mObservations.erase(pKF);

            if(mpRefKF==pKF)
                mpRefKF = mObservations.empty() ? nullptr : mObservations.begin()->first;

            // 如果只有2个或更少的观测，则丢弃该点
            if(!mbFromLoadedMap && nObs<=MAPPOINT_MIN_OBS_FOR_BAD)
                bBad=true;
        }
    }

    if(bBad)
        SetBadFlag();
}

KeyFrameMap<size_t> MapPoint::GetObservations()
{
    unique_lock<mutex> lock(mMutexFeatures);
    return mObservations;
}

void MapPoint::ShareObservations(KeyFrameMap<int>& counter, unsigned long excludeId)
{
    unique_lock<mutex> lock(mMutexFeatures);
    for(KeyFrameMap<size_t>::const_iterator mit=mObservations.begin(), mend=mObservations.end(); mit!=mend; mit++)
    {
        KeyFrame* pKF = mit->first;
        if(pKF->mnId == excludeId || pKF->isBad())
            continue;
        counter[pKF]++;
    }
}

int MapPoint::GetRedundantObservationsCount(KeyFrame* pKF, int scaleLevel)
{
    if (nObs.load(std::memory_order_relaxed) < 3)
        return 0;

    unique_lock<mutex> lock(mMutexFeatures);
    int count = 0;
    for(KeyFrameMap<size_t>::const_iterator mit=mObservations.begin(), mend=mObservations.end(); mit!=mend; mit++)
    {
        KeyFrame* pKFi = mit->first;
        if(pKFi==pKF || pKFi->isBad())
            continue;
        if(mit->second >= pKFi->mvKeysUn.size())
            continue;
        const int &scaleLeveli = pKFi->mvKeysUn[mit->second].octave;
        if(scaleLeveli<=scaleLevel+MAPPOINT_SCALE_LEVEL_TOL)
        {
            count++;
        }
    }
    return count;
}

int MapPoint::Observations() const
{
    return nObs.load(std::memory_order_relaxed);
}

void MapPoint::SetBadFlag()
{
    KeyFrameMap<size_t> obs;
    {
        unique_lock<mutex> lock1(mMutexFeatures);
        unique_lock<mutex> lock2(mMutexPos);
        mbBad=true;
        obs = mObservations;
        mObservations.clear();
    }
    for(KeyFrameMap<size_t>::iterator mit=obs.begin(), mend=obs.end(); mit!=mend; mit++)
    {
        KeyFrame* pKF = mit->first;
        pKF->EraseMapPointMatch(mit->second);
    }

    mpMap->EraseMapPoint(this, true);
}

MapPoint* MapPoint::GetReplaced()
{
    // Replace 在置坏标志的同一临界区内以 release 写入，这里 acquire 读取即可
    return mpReplaced.load(std::memory_order_acquire);
}

void MapPoint::Replace(MapPoint* pMP)
{
    if(pMP->mnId==this->mnId)
        return;
    // 目标点已坏则不合并（否则观测会被并入死点丢失）
    if(pMP->isBad())
        return;

    int nvisible, nfound;
    KeyFrameMap<size_t> obs;
    {
        unique_lock<mutex> lock1(mMutexFeatures);
        unique_lock<mutex> lock2(mMutexPos);
        obs=mObservations;
        mObservations.clear();
        mbBad=true;
        nvisible = mnVisible.load(std::memory_order_relaxed);
        nfound = mnFound.load(std::memory_order_relaxed);
        mpReplaced.store(pMP, std::memory_order_release);
    }

    for(KeyFrameMap<size_t>::iterator mit=obs.begin(), mend=obs.end(); mit!=mend; mit++)
    {
        // 替换关键帧中的测量值
        KeyFrame* pKF = mit->first;

        if(!pMP->IsInKeyFrame(pKF))
        {
            pKF->ReplaceMapPointMatch(mit->second, pMP);
            pMP->AddObservation(pKF,mit->second);
        }
        else
        {
            pKF->EraseMapPointMatch(mit->second);
        }
    }
    pMP->IncreaseFound(nfound);
    pMP->IncreaseVisible(nvisible);
    pMP->ComputeDistinctiveDescriptors();

    mpMap->EraseMapPoint(this, true);
}

bool MapPoint::isBad()
{
    return mbBad.load(std::memory_order_relaxed);
}

void MapPoint::IncreaseVisible(int n)
{
    mnVisible.fetch_add(n, std::memory_order_relaxed);
}

void MapPoint::IncreaseFound(int n)
{
    mnFound.fetch_add(n, std::memory_order_relaxed);
}

float MapPoint::GetFoundRatio()
{
    // mnVisible 至少为 1（构造函数初始化）
    return static_cast<float>(mnFound.load(std::memory_order_relaxed)) /
           mnVisible.load(std::memory_order_relaxed);
}

void MapPoint::ComputeDistinctiveDescriptors()
{
    // 锁内拷贝描述子字节：副本自包含，后续无锁计算不依赖 KeyFrame 生命周期
    uint8_t descBuf[MAPPOINT_DESC_MAX_OBS][ORB_DESC_COLS];
    size_t nDescs = 0;

    {
        unique_lock<mutex> lock1(mMutexFeatures);
        if(mbBad || mObservations.empty())
            return;

        for(const auto& mit : mObservations)
        {
            KeyFrame* pKF = mit.first;
            if(pKF && !pKF->isBad() && nDescs < MAPPOINT_DESC_MAX_OBS)
            {
                if(mit.second >= (size_t)pKF->mDescriptors.rows)
                    continue; // 观测索引失效（描述子行数不足），跳过
                std::memcpy(descBuf[nDescs], pKF->mDescriptors.ptr<uint8_t>(mit.second), ORB_DESC_COLS);
                nDescs++;
            }
        }
    }

    if(nDescs == 0)
        return;

    const size_t N = nDescs;

    // 快速路径：1 个或 2 个观测时无需计算距离矩阵
    if (N <= 2)
    {
        unique_lock<mutex> lock(mMutexFeatures);
        std::atomic_store(&mDescriptor, std::make_shared<const mcv::Mat>(
            mcv::Mat(1, ORB_DESC_COLS, MCV_8U, descBuf[0]).clone()));
        return;
    }

    int distsMat[MAPPOINT_DESC_MAX_OBS][MAPPOINT_DESC_MAX_OBS];

    for(size_t i = 0; i < N; ++i)
    {
        distsMat[i][i] = 0;
        for(size_t j = i + 1; j < N; ++j)
        {
            int distij = ORBmatcher::DescriptorDistance(descBuf[i], descBuf[j]);
            distsMat[i][j] = distij;
            distsMat[j][i] = distij;
        }
    }

    int BestMedian = INT_MAX;
    int BestIdx = 0;

    // 直接对矩阵行做选择：该行此后不再使用
    const size_t medianIdx = (N - 1) / 2;
    for(size_t i = 0; i < N; ++i)
    {
        std::nth_element(distsMat[i], distsMat[i] + medianIdx, distsMat[i] + N);
        const int median = distsMat[i][medianIdx];

        if(median < BestMedian)
        {
            BestMedian = median;
            BestIdx = (int)i;
        }
    }

    {
        unique_lock<mutex> lock(mMutexFeatures);
        std::atomic_store(&mDescriptor, std::make_shared<const mcv::Mat>(
            mcv::Mat(1, ORB_DESC_COLS, MCV_8U, descBuf[BestIdx]).clone()));
    }
}

mcv::Mat MapPoint::GetDescriptor()
{
    // 原子读取 shared_ptr 后 clone
    std::shared_ptr<const mcv::Mat> d = std::atomic_load(&mDescriptor);
    if(d)
        return d->clone();
    return mcv::Mat();
}

int MapPoint::GetIndexInKeyFrame(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutexFeatures);
    if(mObservations.count(pKF))
        return mObservations[pKF];
    else
        return -1;
}

bool MapPoint::IsInKeyFrame(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutexFeatures);
    return (mObservations.count(pKF));
}

void MapPoint::UpdateNormalAndDepth()
{
    mcv::Point3f cameraCenters[64];
    size_t nSampledObservations = 0;
    KeyFrame* pRefKF;
    size_t refIdx;
    mcv::Point3f pos;

    {
        unique_lock<mutex> lock1(mMutexFeatures);
        unique_lock<mutex> lock2(mMutexPos);
        if(mbBad || mObservations.empty())
            return;
        pos = mcv::Point3f(mWorldPos.at<float>(0), mWorldPos.at<float>(1), mWorldPos.at<float>(2));

        // 采样上限只用于平均法向，参考关键帧的观测索引始终单独查找。
        auto reference = mObservations.find(mpRefKF);
        if(reference == mObservations.end() || !reference->first || reference->first->isBad())
        {
            reference = std::find_if(mObservations.begin(), mObservations.end(),
                                     [](const KeyFrameMap<size_t>::value_type& observation) {
                return observation.first && !observation.first->isBad();
            });
            if(reference == mObservations.end())
                return;
        }
        pRefKF = mpRefKF = reference->first;
        refIdx = reference->second;

        for(const auto& observation : mObservations)
        {
            if(nSampledObservations == sizeof(cameraCenters) / sizeof(cameraCenters[0]))
                break;
            KeyFrame* pKF = observation.first;
            if(pKF && !pKF->isBad())
                pKF->GetCameraCenter(cameraCenters[nSampledObservations++]);
        }
    }

    if(nSampledObservations == 0)
        return;

    mcv::Mat normal = mcv::Mat::zeros(3,1,MCV_32F);
    size_t valid = 0;
    for(size_t i = 0; i < nSampledObservations; ++i)
    {
        const float nx = pos.x - cameraCenters[i].x;
        const float ny = pos.y - cameraCenters[i].y;
        const float nz = pos.z - cameraCenters[i].z;
        const float normSq = nx*nx + ny*ny + nz*nz;
        if(normSq > 1e-12f && std::isfinite(normSq)) {
            ++valid;
            const float invNorm = 1.0f / sqrt(normSq);
            normal.at<float>(0) += nx * invNorm;
            normal.at<float>(1) += ny * invNorm;
            normal.at<float>(2) += nz * invNorm;
        }
    }

    if (!valid) return;
    mcv::Point3f pRefOwi;
    pRefKF->GetCameraCenter(pRefOwi);

    const float pcx = pos.x - pRefOwi.x;
    const float pcy = pos.y - pRefOwi.y;
    const float pcz = pos.z - pRefOwi.z;
    const float dist = sqrt(pcx*pcx + pcy*pcy + pcz*pcz);

    const int level = (refIdx < pRefKF->mvKeysUn.size()) ? pRefKF->mvKeysUn[refIdx].octave : 0;
    if (!(dist > 0.f) || !std::isfinite(dist) || level < 0 || pRefKF->mnScaleLevels <= level ||
        size_t(pRefKF->mnScaleLevels) > pRefKF->mvScaleFactors.size()) return;
    const float levelScaleFactor = pRefKF->mvScaleFactors[level];
    const int nLevels = pRefKF->mnScaleLevels;

    {
        unique_lock<mutex> lock3(mMutexPos);
        mfMaxDistance = dist*levelScaleFactor;
        mfMinDistance = mfMaxDistance/pRefKF->mvScaleFactors[nLevels-1];
        mNormalVector = normal / static_cast<float>(valid);
        mfMinDistInvariance.store(MAPPOINT_MIN_DIST_INVARIANCE_FACTOR*mfMinDistance, std::memory_order_relaxed);
        mfMaxDistInvariance.store(MAPPOINT_MAX_DIST_INVARIANCE_FACTOR*mfMaxDistance, std::memory_order_relaxed);
    }
}

float MapPoint::GetMinDistanceInvariance()
{
    return mfMinDistInvariance.load(std::memory_order_relaxed);
}

float MapPoint::GetMaxDistanceInvariance()
{
    return mfMaxDistInvariance.load(std::memory_order_relaxed);
}

// 两个 PredictScale 重载的公共实现：第一个满足 maxDistance <= currentDist * s[level] 的层
int MapPoint::PredictScaleFromMaxDist(const float maxDistance, const float currentDist,
                                      const std::vector<float>& vScaleFactors, const int nLevels)
{
    int nScale = 0;
    for (; nScale < nLevels; ++nScale)
    {
        if (maxDistance <= currentDist * vScaleFactors[nScale])
            break;
    }
    if (nScale >= nLevels)
        nScale = nLevels - 1;
    return nScale;
}

int MapPoint::PredictScale(const float &currentDist, KeyFrame* pKF)
{
    float maxDistance;
    {
        unique_lock<mutex> lock(mMutexPos);
        maxDistance = mfMaxDistance;
    }
    return PredictScaleFromMaxDist(maxDistance, currentDist, pKF->mvScaleFactors, pKF->mnScaleLevels);
}

int MapPoint::PredictScale(const float &currentDist, Frame* pF)
{
    float maxDistance;
    {
        unique_lock<mutex> lock(mMutexPos);
        maxDistance = mfMaxDistance;
    }
    return PredictScaleFromMaxDist(maxDistance, currentDist, pF->mvScaleFactors, pF->mnScaleLevels);
}

void MapPoint::GetTrackingSnapshot(mcv::Point3f& pos, mcv::Point3f& normal, float& maxDistance, float& minWindow, float& maxWindow)
{
    // isInFrustum 需要位置、法向和 mfMaxDistance：一次加锁取出
    std::unique_lock<std::mutex> lock(mMutexPos);
    pos.x = mWorldPos.at<float>(0);
    pos.y = mWorldPos.at<float>(1);
    pos.z = mWorldPos.at<float>(2);
    normal.x = mNormalVector.at<float>(0);
    normal.y = mNormalVector.at<float>(1);
    normal.z = mNormalVector.at<float>(2);
    maxDistance = mfMaxDistance;
    minWindow = GetMinDistanceInvariance();
    maxWindow = GetMaxDistanceInvariance();
}

void MapPoint::SetMapId(int id)
{
    unique_lock<mutex> lock(mMutexFeatures);
    mnMapId = id;
}

int MapPoint::GetMapId()
{
    unique_lock<mutex> lock(mMutexFeatures);
    return mnMapId;
}

} // namespace ORB_SLAM2