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

#ifndef LOCALMAPPING_H
#define LOCALMAPPING_H

#include "KeyFrame.h"
#include "Map.h"
#include "LoopClosing.h"
#include "Tracking.h"
#include "KeyFrameDatabase.h"

#include <mutex>
#include <condition_variable>
#include <atomic>

namespace ORB_SLAM2
{

class Tracking;
class LoopClosing;
class Map;

class LocalMapping
{
public:
    LocalMapping(Map* pMap);

    void SetLoopCloser(LoopClosing* pLoopCloser);

    void SetTracker(Tracking* pTracker);
    void SetMap(Map* pMap);
    void ClearQueues();

    // 主循环：处理关键帧、剔除地图点并执行局部 BA
    void Run();

    void InsertKeyFrame(KeyFrame* pKF);

    // 线程同步（停止请求按计数配对：每个 RequestStop 对应一个 Release / CancelStopRequest）
    void RequestStop();
    void CancelStopRequest();
    // 无条件清除全部停止请求，仅供 Reset / Shutdown 路径使用
    void ReleaseAll();

    // 等待 LM 真正进入 Stopped 状态；timeoutMs<0 表示无限等待。返回是否已停止
    bool WaitForStopped(int timeoutMs = -1);

    void RequestReset();
    // 等待 LM 处理完 Reset（已离开 BA 且队列已清空）；true=已完成，false=超时
    void WaitForResetComplete();
    bool Stop();
    void Release();
    bool isStopped();
    bool stopRequested();
    bool AcceptKeyFrames();
    void SetAcceptKeyFrames(bool flag);
    bool SetNotStop(bool flag);

    void InterruptBA();

    void RequestFinish();
    bool isFinished();

    int KeyframesInQueue(){
        std::unique_lock<std::mutex> lock(mMutexNewKFs);
        return mlNewKeyFrames.size();
    }

    // 队列为空且未在处理关键帧；AcceptKeyFrames() 允许缓冲队列，直接读原始标志
    bool IsIdle(){
        return mbAcceptKeyFrames.load(std::memory_order_acquire) && KeyframesInQueue()==0;
    }

protected:

    bool CheckNewKeyFrames();
    void ProcessNewKeyFrame();
    void CreateNewMapPoints();

    void MapPointCulling();
    void SearchInNeighbors();

    void KeyFrameCulling();
    void CheckLimits();

    mcv::Mat ComputeF12(KeyFrame* &pKF1, KeyFrame* &pKF2);

    mcv::Mat SkewSymmetricMatrix(const mcv::Mat &v);

    void ResetIfRequested();
    // 原子化以便事件谓词无锁读取（写入仍在对应 mutex 内，写后统一 NotifyEvent）
    std::atomic<bool> mbResetRequested;
    std::mutex mMutexReset;

    bool mbResetComplete = false;
    std::mutex mMutexResetComplete;
    std::condition_variable mCvResetComplete;

    bool CheckFinish();
    void SetFinish();
    std::atomic<bool> mbFinishRequested;
    bool mbFinished;
    std::mutex mMutexFinish;

    // 主循环事件谓词：队列/停止/完成/重置 任一为真
    bool HasPendingEvent();
    // 在 mMutexEvent 下通知
    void NotifyEvent();

    Map* mpMap;

    LoopClosing* mpLoopCloser = nullptr;
    Tracking* mpTracker = nullptr;

    std::list<KeyFrame*> mlNewKeyFrames;

    KeyFrame* mpCurrentKeyFrame = nullptr;

    std::list<MapPoint*> mlpRecentAddedMapPoints;

    std::mutex mMutexNewKFs;

    std::atomic<bool> mbAbortBA{false};

    std::atomic<bool> mbStopped{false};
    std::atomic<bool> mbStopRequested{false};
    std::atomic<bool> mbNotStop{false};
    std::mutex mMutexStop;
    // 未配对释放的停止请求数（由 mMutexStop 保护）
    int mnStopRequests = 0;

    std::atomic<bool> mbAcceptKeyFrames{true};
    std::mutex mMutexAccept;

    // 事件驱动唤醒：InsertKeyFrame/RequestStop/Release/RequestFinish/RequestReset
    std::mutex mMutexEvent;
    std::condition_variable mCvEvent;
};

} // namespace ORB_SLAM2

#endif // LOCALMAPPING_H