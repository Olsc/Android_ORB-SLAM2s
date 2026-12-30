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

#ifndef MAPPOINT_H
#define MAPPOINT_H

#include"IdOrder.h"
#include"IdOrder.h"
#include"KeyFrame.h"
#include"Frame.h"
#include"Map.h"
#include"Config.h"

#include "mcv/mcv.h"
#include<mutex>
#include<unordered_map>
#include<atomic>
#include<memory>
#include<cstring>

namespace ORB_SLAM2
{

class KeyFrame;
class Map;
class Frame;

class MapPoint
{
    friend class Map;
public:
    MapPoint(const mcv::Mat &Pos, KeyFrame* pRefKF, Map* pMap);
    MapPoint(const mcv::Mat &Pos,  Map* pMap, Frame* pFrame, const int &idxF);
    // 用于加载地图点的轻量级构造函数，无观测值
    MapPoint(const mcv::Mat &Pos, Map* pMap);

    void SetWorldPos(const mcv::Mat &Pos);
    void SetWorldPos(const mcv::Point3f &pos);
    mcv::Mat GetWorldPos();
    void GetWorldPos(mcv::Point3f& out);

    mcv::Mat GetNormal();
    void GetNormal(mcv::Point3f& out);
    KeyFrame* GetReferenceKeyFrame();

    KeyFrameMap<size_t> GetObservations();
    template<typename F>
    void ForEachObservation(F&& func) {
        std::unique_lock<std::mutex> lock(mMutexFeatures);
        for(const auto& mit : mObservations) {
            func(mit.first, mit.second);
        }
    }

    void ShareObservations(KeyFrameMap<int>& counter, unsigned long excludeId = -1);
    int GetRedundantObservationsCount(KeyFrame* pKF, int scaleLevel);
    int Observations() const;

    void AddObservation(KeyFrame* pKF,size_t idx);
    void EraseObservation(KeyFrame* pKF);
    // 仅在建图、回环、重定位线程已静止时用于迁移已加载点。
    void DetachLoadedObservations();

    int GetIndexInKeyFrame(KeyFrame* pKF);
    bool IsInKeyFrame(KeyFrame* pKF);

    void SetBadFlag();
    bool isBad();

    void Replace(MapPoint* pMP);
    MapPoint* GetReplaced();

    void IncreaseVisible(int n=1);
    void IncreaseFound(int n=1);
    float GetFoundRatio();

    inline int GetFound() const {
        return mnFound.load(std::memory_order_relaxed);
    }

    void ComputeDistinctiveDescriptors();

    mcv::Mat GetDescriptor();
    // 把描述子拷贝到调用方缓冲。返回是否有描述子（无则 out 清零）。依赖 std::atomic_load 的原子引用计数。
    inline bool GetDescriptor(uint8_t out[32]) const {
        std::shared_ptr<const mcv::Mat> d = std::atomic_load(&mDescriptor);
        if(d && !d->empty()) {
            const size_t n = (d->cols < 32) ? static_cast<size_t>(d->cols) : 32u;
            memcpy(out, d->ptr<uint8_t>(0), n);
            if(n < 32) memset(out + n, 0, 32 - n); // 短描述子时尾部必须有定义
            return true;
        }
        memset(out, 0, 32);
        return false;
    }
    // 只判断是否已有描述子，不拷贝
    inline bool HasDescriptor() const {
        std::shared_ptr<const mcv::Mat> d = std::atomic_load(&mDescriptor);
        return d && !d->empty();
    }
    inline void SetDescriptor(const mcv::Mat &desc){
        if(desc.empty()) return;
        std::lock_guard<std::mutex> lock(mMutexFeatures);
        std::atomic_store(&mDescriptor, std::make_shared<const mcv::Mat>(desc.clone()));
    }

    void UpdateNormalAndDepth();

    // 不变性距离边界：预计算 *0.8/*1.2 的结果
    float GetMinDistanceInvariance();
    float GetMaxDistanceInvariance();
    int PredictScale(const float &currentDist, KeyFrame*pKF);
    int PredictScale(const float &currentDist, Frame* pF);
    static int PredictScaleFromMaxDist(const float maxDistance, const float currentDist,
                                       const std::vector<float>& vScaleFactors, const int nLevels);
    // 一次加锁取出位置、法向、最大距离与可见距离窗口。
    void GetTrackingSnapshot(mcv::Point3f& pos, mcv::Point3f& normal, float& maxDistance, float& minWindow, float& maxWindow);
    inline void SetNormalAndDepth(const mcv::Mat &normal, float minD, float maxD){
        std::lock_guard<std::mutex> lock(mMutexPos);
        mNormalVector = normal.clone();
        mfMinDistance = minD;
        mfMaxDistance = maxD;
        mfMinDistInvariance.store(MAPPOINT_MIN_DIST_INVARIANCE_FACTOR*minD, std::memory_order_relaxed);
        mfMaxDistInvariance.store(MAPPOINT_MAX_DIST_INVARIANCE_FACTOR*maxD, std::memory_order_relaxed);
    }
    // MAP1 保存展开后的可见距离窗口，不是原始尺度上下限。
    void RestoreDistanceWindow(const mcv::Mat& normal, float low, float high) {
        std::lock_guard<std::mutex> lock(mMutexPos);
        mNormalVector = normal.clone();
        mfMinDistance = low / MAPPOINT_MIN_DIST_INVARIANCE_FACTOR;
        mfMaxDistance = high / MAPPOINT_MAX_DIST_INVARIANCE_FACTOR;
        mfMinDistInvariance.store(low, std::memory_order_relaxed);
        mfMaxDistInvariance.store(high, std::memory_order_relaxed);
    }

public:
    long unsigned int mnId;
    static long unsigned int nNextId;
    long int mnFirstKFid;
    long int mnFirstFrame;
    std::atomic<int> nObs;

    // 地图ID，用于多地图支持
    int mnMapId = -1;

    void SetMapId(int id);
    int GetMapId();
    Map* GetMap() const { return mpMap; }
    // 标记从持久化地图加载的点
    bool mbFromLoadedMap = false;
    // 跟踪使用的变量
    float mTrackProjX = 0.0f;
    float mTrackProjY = 0.0f;
    float mTrackProjXR = 0.0f;
    bool mbTrackInView = false;
    int mnTrackScaleLevel = 0;
    float mTrackViewCos = 0.0f;
    long unsigned int mnTrackReferenceForFrame;
    long unsigned int mnLastFrameSeen;

    // 局部建图使用的变量
    long unsigned int mnBALocalForKF;
    long unsigned int mnFuseCandidateForKF;
    // 点云写入去重标记（只由帧处理线程的 writePointCloudToSharedMemory 读写）
    uint32_t mnRenderedForSeq = 0;

    // 回环闭合使用的变量
    long unsigned int mnLoopPointForKF;
    long unsigned int mnCorrectedByKF;
    long unsigned int mnCorrectedReference;
    mcv::Mat mPosGBA;
    long unsigned int mnBAGlobalForKF;

protected:

    // 绝对坐标位置
    mcv::Mat mWorldPos;

    // 观测该点的关键帧及在关键帧中的索引
    KeyFrameMap<size_t> mObservations;

    // 平均观测方向
    mcv::Mat mNormalVector;

    // 用于快速匹配的最佳描述子
    std::shared_ptr<const mcv::Mat> mDescriptor;

    // 参考关键帧
    KeyFrame* mpRefKF;

    // 跟踪计数器
    std::atomic<int> mnVisible;
    std::atomic<int> mnFound;

    // 坏点标志
    std::atomic<bool> mbBad;
    std::atomic<MapPoint*> mpReplaced;

    // 尺度不变性距离（原始值）与其预计算不变性边界
    float mfMinDistance;
    float mfMaxDistance;
    std::atomic<float> mfMinDistInvariance{0.0f};
    std::atomic<float> mfMaxDistInvariance{0.0f};

    Map* mpMap;

    mutable std::mutex mMutexPos;
    mutable std::mutex mMutexFeatures;
};

} // namespace ORB_SLAM2

#endif // MAPPOINT_H