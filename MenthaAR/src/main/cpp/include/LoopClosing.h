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

#ifndef LOOPCLOSING_H
#define LOOPCLOSING_H

#include "KeyFrame.h"
#include "LocalMapping.h"
#include "Map.h"
#include "Tracking.h"

#include "KeyFrameDatabase.h"

#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <set>
#include <map>
#include <list>
#include <utility>
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"

namespace ORB_SLAM2
{

class Tracking;
class LocalMapping;
class KeyFrameDatabase;

class LoopClosing
{
public:

    typedef std::pair<KeyFrameSet,int> ConsistentGroup;
    typedef std::map<KeyFrame*,g2o::Sim3,IdLess<KeyFrame>,
        Eigen::aligned_allocator<std::pair<KeyFrame *const, g2o::Sim3> > > KeyFrameAndPose;

public:

    LoopClosing(Map* pMap, KeyFrameDatabase* pDB);

    void SetTracker(Tracking* pTracker);

    void SetLocalMapper(LocalMapping* pLocalMapper);
    void SetMap(Map* pMap);

    // 主循环：取出关键帧并执行闭环检测与校正
    void Run();

    void InsertKeyFrame(KeyFrame *pKF);

    void RequestReset();
    void WaitForResetComplete();

    // 清空回环关键帧队列，用于 CreateNewMap 流程。
    void ClearQueue();

    // 在独立线程中执行全局 BA
    void RunGlobalBundleAdjustment(unsigned long nLoopKF);

    // 中止正在运行的 GBA 并 join 其线程。由 CorrectLoop 的二次回环路径与 System::Shutdown 调用。
    void RequestStopGBA();

    bool isRunningGBA(){
        std::unique_lock<std::mutex> lock(mMutexGBA);
        return mbRunningGBA;
    }
    bool isFinishedGBA(){
        std::unique_lock<std::mutex> lock(mMutexGBA);
        return mbFinishedGBA;
    }

    // 队列为空、未在处理关键帧、GBA 未运行
    bool IsIdle(){
        if(mbProcessing.load(std::memory_order_acquire)) return false;
        {
            std::unique_lock<std::mutex> lock(mMutexLoopQueue);
            if(!mlpLoopKeyFrameQueue.empty()) return false;
        }
        return !isRunningGBA();
    }

    void RequestFinish();

    bool isFinished();

protected:

    bool CheckNewKeyFrames();

    bool DetectLoop();

    bool ComputeSim3();

    void SearchAndFuse(const KeyFrameAndPose &CorrectedPosesMap);

    void CorrectLoop();

    void ResetIfRequested();
    // 原子化以便事件谓词无锁读取（写入后统一 NotifyEvent）
    std::atomic<bool> mbResetRequested;
    // 正在执行 DetectLoop/ComputeSim3/CorrectLoop
    std::atomic<bool> mbProcessing{false};
    std::mutex mMutexReset;

    bool mbResetComplete = false;
    std::mutex mMutexResetComplete;
    std::condition_variable mCvResetComplete;

    bool CheckFinish();
    void SetFinish();
    std::atomic<bool> mbFinishRequested;
    bool mbFinished;
    std::mutex mMutexFinish;

    // 主循环事件谓词与事件通知（与 LocalMapping 同一套模式）
    bool HasPendingEvent();
    void NotifyEvent();

    Map* mpMap;
    Tracking* mpTracker = nullptr;

    KeyFrameDatabase* mpKeyFrameDB;

    LocalMapping *mpLocalMapper = nullptr;

    std::list<KeyFrame*> mlpLoopKeyFrameQueue;

    std::mutex mMutexLoopQueue;

    // 回环检测器参数
    float mnCovisibilityConsistencyTh;

    // 回环检测器变量
    KeyFrame* mpCurrentKF = nullptr;
    KeyFrame* mpMatchedKF;
    std::vector<ConsistentGroup> mvConsistentGroups;
    std::vector<KeyFrame*> mvpEnoughConsistentCandidates;
    std::vector<KeyFrame*> mvpCurrentConnectedKFs;
    std::vector<MapPoint*> mvpCurrentMatchedPoints;
    std::vector<MapPoint*> mvpLoopMapPoints;
    mcv::Mat mScw;
    g2o::Sim3 mg2oScw;

    long unsigned int mLastLoopKFid;

    // 事件驱动唤醒
    std::mutex mMutexEvent;
    std::condition_variable mCvEvent;

    // 全局光束调整相关变量
    bool mbRunningGBA;
    bool mbFinishedGBA;
    std::atomic<bool> mbStopGBA;
    std::mutex mMutexGBA;
    std::thread mThreadGBA;
    std::mutex mMutexGBAJoin;

    int mnFullBAIdx;
};

} // namespace ORB_SLAM2

#endif // LOOPCLOSING_H