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
#include "Common.h"
#include "System.h"
#include "Converter.h"
#include "Map.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "HBSTTypes.h"
#include "ORBextractor.h"
#include "MenthaProfiler.h"
#include <deque>
#include <fstream>
#include <thread>
#include <chrono>
#include <condition_variable>
#include <Eigen/Core>
#include <iomanip>
#include <sstream>
#include <atomic>
#include <memory>
#include <unordered_set>

namespace ORB_SLAM2
{

System::System(const std::string &strSettingsFile, const eSensor sensor):
    mSensor(sensor), mbReset(false), mbResetKeepMap(false), mTrackingState(Tracking::NO_IMAGES_YET)
{
    // 以下欢迎信息暂时注释，勿删
    // std::cout << std::endl <<
    // "ORB-SLAM2 Copyright (C) 2014-2016 Raul Mur-Artal, University of Zaragoza." << std::endl <<
    // "This program comes with ABSOLUTELY NO WARRANTY;" << std::endl  <<
    // "This is free software, and you are welcome to redistribute it" << std::endl <<
    // "under certain conditions. See LICENSE.txt." << std::endl << std::endl;

    // 初始化 ORB 查找表 (自动在内存中生成)
    ORBextractor::InitLUT();

    // 创建关键帧数据库
    mpKeyFrameDatabase = new KeyFrameDatabase();

    // 创建地图
    mpMap = new Map();
    mpMap->mnId = 0;
    mvpMaps.push_back(mpMap);

    // 创建帧绘制器，保存跟踪状态快照
    mpFrameDrawer = new FrameDrawer(mpMap);

    // 初始化跟踪线程
    mpTracker = new Tracking(this, mpFrameDrawer,
                             mpMap, mpKeyFrameDatabase, strSettingsFile, mSensor);

    // 初始化局部建图线程并启动
    mpLocalMapper = new LocalMapping(mpMap);
    mptLocalMapping = new std::thread(&ORB_SLAM2::LocalMapping::Run,mpLocalMapper);

    // 初始化回环闭合线程并启动
    mpLoopCloser = new LoopClosing(mpMap, mpKeyFrameDatabase);
    mptLoopClosing = new std::thread(&ORB_SLAM2::LoopClosing::Run, mpLoopCloser);

    // 设置线程间的指针
    mpTracker->SetLocalMapper(mpLocalMapper);
    mpTracker->SetLoopClosing(mpLoopCloser);

    mpLocalMapper->SetTracker(mpTracker);
    mpLocalMapper->SetLoopCloser(mpLoopCloser);

    mpLoopCloser->SetTracker(mpTracker);
    mpLoopCloser->SetLocalMapper(mpLocalMapper);
}

void System::UpdateCalibration(float fx, float fy, float cx, float cy)
{
    if(mpTracker)
        mpTracker->UpdateCalibration(fx, fy, cx, cy);
}

mcv::Mat System::TrackMonocular(const mcv::Mat &im, const double &timestamp)
{
    VT_PROFILE_FUNCTION();
    if(mSensor!=MONOCULAR)
    {
        LOGE("TrackMonocular: 传感器未设置为单目");
        exit(-1);
    }

    // 检查重置
    {
        std::unique_lock<std::mutex> lock(mMutexReset);
        if(mbReset)
        {
            // 如果 LM 正处于 Stopped 状态等待 Release，需要先唤醒它，否则 RequestReset 设置的标志永远不会被 LM 读取到。
            if (mpLocalMapper) {
                mpLocalMapper->ReleaseAll();
            }

            if(mbResetKeepMap) {
                mpTracker->ClearTrackingState();
            } else {
                mpTracker->Reset();
            }
            mbReset = false;
            mbResetKeepMap = false;
        }
    }

    mcv::Mat Tcw = mpTracker->GrabImageMonocular(im,timestamp);

    std::unique_lock<std::mutex> lock2(mMutexState);
    mTrackingState = mpTracker->mState;
    mTrackedMapPoints = mpTracker->mCurrentFrame.mvpMapPoints;
#ifndef __ANDROID__
    // 关键点快照仅供桌面/psvita 平台的可视化叠加使用
    mTrackedKeyPointsUn = mpTracker->mCurrentFrame.mvKeysUn;
#endif
    return Tcw;
}

bool System::WaitForBackendIdle(int timeoutMs)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for(;;)
    {
        // 建图、闭环、后台重定位均空闲后再确认一次，LM 向 LC 投递关键帧期间不算空闲
        if(mpLocalMapper->IsIdle() && mpLoopCloser->IsIdle() && mpTracker->IsRelocIdle())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            if(mpLocalMapper->IsIdle() && mpLoopCloser->IsIdle() && mpTracker->IsRelocIdle())
                return true;
        }
        if(std::chrono::steady_clock::now() > deadline)
            return false;
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

bool System::MapChanged()
{
    static std::atomic<int> n{0};
    int curn = mpMap->GetLastBigChangeIdx();
    int prev = n.load(std::memory_order_relaxed);
    while(prev < curn && !n.compare_exchange_weak(prev, curn)) {}
    return prev < curn;
}

void System::Reset(bool bKeepMap)
{
    std::unique_lock<std::mutex> lock(mMutexReset);
    if(bKeepMap) {
        LOGD("系统::请求重置 (保留地图模式)");
    }
    mbReset = true;
    mbResetKeepMap = bKeepMap;
}

void System::Shutdown()
{
    // 幂等保护
    if(!mptLocalMapping && !mptLoopClosing)
        return;

    // 先停后台重定位线程（防止 join 期间仍访问地图数据）
    if(mpTracker)
        mpTracker->StopGlobalRelocThread();

    // 停止可能正在运行的 GBA（join 而非 detach，见 LoopClosing::RequestStopGBA）
    if(mpLoopCloser)
        mpLoopCloser->RequestStopGBA();

    mpLocalMapper->RequestFinish();
    mpLoopCloser->RequestFinish();

    // 确定性等待
    if(mptLocalMapping && mptLocalMapping->joinable())
        mptLocalMapping->join();
    if(mptLoopClosing && mptLoopClosing->joinable())
        mptLoopClosing->join();

    delete mptLocalMapping; mptLocalMapping = nullptr;
    delete mptLoopClosing;  mptLoopClosing = nullptr;
}

System::~System()
{
    Shutdown();
    // Shutdown 后各线程均已 join，按依赖序释放子模块
    // Map 析构不调用 clear()，需在此显式 clear() 后再 delete
    delete mpTracker; // Tracking 析构不再有线程成员（后台线程已停）
    delete mpLocalMapper;
    delete mpLoopCloser;
    delete mpFrameDrawer;
    delete mpKeyFrameDatabase;
    for(Map* pMap : mvpMaps)
    {
        if(pMap) { pMap->clear(); delete pMap; }
    }
    mvpMaps.clear();
    mpMap = nullptr;
}

void System::SaveKeyFrameTrajectoryTUM(const std::string &filename)
{
    std::vector<KeyFrame*> vpKFs = mpMap->GetAllKeyFrames();
    std::sort(vpKFs.begin(),vpKFs.end(),KeyFrame::lId);

    std::ofstream f;
    f.open(filename.c_str());
    f << std::fixed;

    for(size_t i=0; i<vpKFs.size(); i++)
    {
        KeyFrame* pKF = vpKFs[i];

        if(pKF->isBad())
            continue;

        // R = GetRotation().t()，t = 相机中心
        float Rf[9];
        pKF->GetRotation(Rf);
        mcv::Point3f t;
        pKF->GetCameraCenter(t);

        Eigen::Matrix3d Rm;
        Rm << Rf[0], Rf[1], Rf[2],
              Rf[3], Rf[4], Rf[5],
              Rf[6], Rf[7], Rf[8];
        Eigen::Quaterniond q(Rm.transpose());
        std::vector<float> qv(4);
        qv[0] = (float)q.x(); qv[1] = (float)q.y(); qv[2] = (float)q.z(); qv[3] = (float)q.w();

        f << std::setprecision(6) << pKF->mTimeStamp << std::setprecision(7) << " " << t.x << " " << t.y << " " << t.z
          << " " << qv[0] << " " << qv[1] << " " << qv[2] << " " << qv[3] << std::endl;
    }

    f.close();
}

int System::GetTrackingState()
{
    std::unique_lock<std::mutex> lock(mMutexState);
    return mTrackingState;
}

std::vector<MapPoint*> System::GetTrackedMapPoints()
{
    std::unique_lock<std::mutex> lock(mMutexState);
    return mTrackedMapPoints;
}

std::vector<mcv::KeyPoint> System::GetTrackedKeyPointsUn()
{
    std::unique_lock<std::mutex> lock(mMutexState);
    return mTrackedKeyPointsUn;
}

float System::GetRelocAlignConfidence()
{
    return mpTracker ? mpTracker->GetAlignConfidence() : 0.0f;
}

float System::GetRelocMatchScore()
{
    return mpTracker ? mpTracker->GetRelocMatchScore() : 0.0f;
}

bool System::HasMapAlignment()
{
    return mpTracker && mpTracker->HasMapAlignment();
}

bool System::HasLoadedMap()
{
    return mpTracker && mpTracker->HasLoadedMapData();
}

// 完整拆除并释放旧子地图。前提由 CreateNewMap 时序保证：reloc 已 join、LM/LC 队列已清空、Tracking 线程串行执行、目标非当前地图，故可安全直删。
void System::RetireSubmap(Map* pOldMap)
{
    const vector<KeyFrame*> vpKFs = pOldMap->GetAllKeyFrames();
    const vector<MapPoint*> vpOwnMPs = pOldMap->GetAllMapPoints();

    // 归属判定用容器成员关系及 GetMap() 双重校验（点/帧是否属于本图）
    KeyFrameSet spDyingKFs(vpKFs.begin(), vpKFs.end());
    MapPointSet spOwnMPs(vpOwnMPs.begin(), vpOwnMPs.end());

    // 先剥离存活地图点对本图 KF 的观测（迁移点、跨图回环融合产物），否则先删 KF 会留下悬挂观测指针，后续法线/坏点判定将解引用已释放内存
    MapPointSet spForeignSeen;
    for (size_t i = 0; i < vpKFs.size(); ++i) {
        KeyFrame* pKF = vpKFs[i];
        if (!pKF) continue;
        const vector<MapPoint*> vMatches = pKF->GetMapPointMatches();
        for (size_t j = 0; j < vMatches.size(); ++j) {
            MapPoint* pForeign = vMatches[j];
            // 本图自有点随后整体销毁；同一外点只处理一次（观测可跨多个待删 KF）
            if (!pForeign || spOwnMPs.count(pForeign) || pForeign->GetMap() == pOldMap || !spForeignSeen.insert(pForeign).second)
                continue;

            // 预先存在的坏点不碰不删，只回收剥离过程中退役的对象
            const bool bWasBad = pForeign->isBad();
            if (bWasBad)
                continue;

            // 预收集该点在本图 KF 上的全部观测（GetObservations 返回值拷贝，后续不再遍历其内部状态，规避摘除过程中的对象状态变化）
            vector<KeyFrame*> vObsToErase;
            const KeyFrameMap<size_t> obs = pForeign->GetObservations();
            for (KeyFrameMap<size_t>::const_iterator it = obs.begin(); it != obs.end(); ++it) {
                if (spDyingKFs.count(it->first))
                    vObsToErase.push_back(it->first);
            }

            // EraseObservation 在 nObs<=阈值时触发 SetBadFlag：只摘引用并移入外点所属 Map 的 Trash，不直接 delete 外点对象
            // 外点内存由所属 Map 的生命周期管理，在此 delete 会引发 Destroyed Mutex/UAF 崩溃
            for (size_t k = 0; k < vObsToErase.size(); ++k)
                pForeign->EraseObservation(vObsToErase[k]);
        }
    }

    // 再置空存活 KF 匹配数组中对本图点的残留引用（NULL 为数组合法状态），被改动的 KF 记录下来，最后重算共视连接
    KeyFrameSet spTouchedSurvivorKFs;
    for (size_t m = 0; m < mvpMaps.size(); ++m) {
        Map* pMap = mvpMaps[m];
        if (!pMap || pMap == pOldMap)
            continue;
        const vector<KeyFrame*> vpSurvKFs = pMap->GetAllKeyFrames();
        for (size_t i = 0; i < vpSurvKFs.size(); ++i) {
            KeyFrame* pKF = vpSurvKFs[i];
            if (!pKF) continue;
            const vector<MapPoint*> vMatches = pKF->GetMapPointMatches();
            for (size_t j = 0; j < vMatches.size(); ++j) {
                MapPoint* pMP = vMatches[j];
                if (pMP && (spOwnMPs.count(pMP) || pMP->GetMap() == pOldMap)) {
                    pKF->EraseMapPointMatch(j);
                    spTouchedSurvivorKFs.insert(pKF);
                }
            }
        }
    }

    // 关键帧从共享候选库显式摘除：KeyFrame 无析构清理，漏摘会导致重定位/回环候选表悬挂
    for (size_t i = 0; i < vpKFs.size(); ++i) {
        if (vpKFs[i])
            mpKeyFrameDatabase->erase(vpKFs[i]);
    }

    // 复用 Map::clear 的锁外删除模式整体释放本图内容；跨图幸存者引用已剥离
    pOldMap->clear();

    // 重算被改动幸存 KF 的共视连接，剔除指向已删除对象的死边
    for (KeyFrameSet::iterator it = spTouchedSurvivorKFs.begin();
         it != spTouchedSurvivorKFs.end(); ++it) {
        (*it)->UpdateConnections();
    }
}

void System::CreateNewMap()
{
    // 创建频率限制由 Tracking 侧帧计数冷却（TRACKING_NEW_MAP_COOLDOWN_FRAMES）承担

    LOGD("System::CreateNewMap 开始创建新子地图");

    // 1. 暂停 LocalMapping/LoopClosing 接收新数据
    if (mpLocalMapper) {
        mpLocalMapper->SetAcceptKeyFrames(false);
        mpLocalMapper->InterruptBA();
        mpLocalMapper->ClearQueues();
        // 释放 LM 线程
        mpLocalMapper->ReleaseAll();
    }

    // 清空回环队列中的旧地图关键帧，防止其进入新地图的 CorrectLoop
    if (mpLoopCloser) {
        mpLoopCloser->ClearQueue();
    }

    // 2. 停止后台重定位线程
    if (mpTracker) {
        mpTracker->StopGlobalRelocThread();
    }

    // 3. 清空与旧 Map 绑定的重定位/对齐缓存
    // 此时后台线程已停止，无竞争。不清 Map 本身，旧 Map 继续保留在 mvpMaps 中。
    if (mpTracker) {
        mpTracker->ClearRelocCacheForMapSwitch();
    }

    if (mpTracker) {
        // 4. 恢复新地图上的正常建图
        mpTracker->InformOnlyTracking(false);
    }

    // 5. 创建新 Map 并切换
    // 已加载地图点可能位于任一子地图（切图后不再跟随 mpMap），需从全部子地图收集并迁出
    std::vector<MapPoint*> savedLoadedMPs;
    {
        for(Map* pMap : mvpMaps) {
            if(!pMap) continue;
            std::vector<MapPoint*> allMPs = pMap->GetAllMapPoints();
            for(MapPoint* p : allMPs) {
                if(p && !p->isBad() && p->mbFromLoadedMap) {
                    savedLoadedMPs.push_back(p);
                    pMap->EraseMapPoint(p, false);
                }
            }
        }
        if(!savedLoadedMPs.empty()) {
            LOGD("System::CreateNewMap 从子地图移出 %d 个已加载地图点（待迁移到新地图）",
                 (int)savedLoadedMPs.size());
        }
    }

    // 限制子地图总数，超出时删除最旧的地图（id=0 的初始地图不删）
    if ((int)mvpMaps.size() >= MAX_SUBMAP_COUNT) {
        // 逐出前必须确认 LM 已完全退出当前 LocalBundleAdjustment：
        // SetAcceptKeyFrames/InterruptBA/ClearQueues 只置标志与清队列，不保证 BA 已返回
        bool bLmIdle = true;
        if (mpLocalMapper) {
            mpLocalMapper->RequestReset();
            bLmIdle = mpLocalMapper->WaitForResetComplete();
            if (!bLmIdle)
                LOGD("System::CreateNewMap 等待 LM 退出 BA 超时，本轮跳过子地图逐出");
        }
        // 找出最旧的非 id=0 地图并完整拆除
        for (size_t i = 1; bLmIdle && i < mvpMaps.size(); ++i) {
            if (mvpMaps[i] && mvpMaps[i] != mpMap) {
                LOGD("System::CreateNewMap 子地图数=%zu 达上限=%d，完整拆除旧地图 id=%lu",
                     mvpMaps.size(), MAX_SUBMAP_COUNT, mvpMaps[i]->mnId);
                Map* pOldMap = mvpMaps[i];
                mvpMaps.erase(mvpMaps.begin() + i);
                RetireSubmap(pOldMap); // 跨图引用剥离、候选库摘除、全量释放
                break;
            }
        }
    }

    Map* pNewMap = new Map();
    pNewMap->mnId = mnNextMapId++; // 单调递增，逐出旧地图后 ID 不复用
    mvpMaps.push_back(pNewMap);

    LOGD("System::CreateNewMap 新地图 ID=%lu (旧地图保留为子地图，共 %zu 个)",
         pNewMap->mnId, mvpMaps.size());

    SwitchToMap(pNewMap);

    // 将已加载地图点迁移到新地图，使后台重定位线程在新地图中仍可访问
    if(!savedLoadedMPs.empty()) {
        for(MapPoint* p : savedLoadedMPs) {
            pNewMap->AddMapPoint(p);
        }
        LOGD("System::CreateNewMap 已将 %d 个已加载地图点迁移到新地图 ID=%lu",
             (int)savedLoadedMPs.size(), pNewMap->mnId);
    }

    // 6. 轻量重置跟踪运行时状态
    if (mpTracker) {
        mpTracker->PrepareForNewMap();
    }

    // 7. 重启后台重定位线程
    if (mpTracker) {
        mpTracker->StartGlobalRelocThread();
    }

    // 8. 恢复 LocalMapping
    if (mpLocalMapper) {
        mpLocalMapper->SetAcceptKeyFrames(true);
    }

    // 若迁移了已加载点，标记重建重定位缓存
    if(!savedLoadedMPs.empty() && mpTracker) {
        mpTracker->InvalidateRefCache();
        LOGD("System::CreateNewMap 已标记重建重定位缓存（%d 个已加载点），新地图可立即匹配",
             (int)savedLoadedMPs.size());
    }

    LOGD("System::CreateNewMap 完成");
}

void System::SwitchToMap(Map* pMap)
{
    // 切图前先把已加载地图点带到目标地图：重定位缓存与投影绑定都只读取当前地图的点集
    MigrateLoadedMapPoints(pMap);

    mpMap = pMap;
    if(mpTracker) {
        mpTracker->SetMap(pMap);
        mpTracker->mnCurrentMapId = (int)pMap->mnId;
    }
    if(mpLocalMapper) mpLocalMapper->SetMap(pMap);
    if(mpLoopCloser) mpLoopCloser->SetMap(pMap);
    if(mpFrameDrawer) mpFrameDrawer->SetMap(pMap);
}

void System::MigrateLoadedMapPoints(Map* pTarget)
{
    if(!pTarget) return;

    std::vector<std::pair<Map*, MapPoint*>> toMove;
    for(Map* pMap : mvpMaps) {
        if(!pMap || pMap == pTarget) continue;
        std::vector<MapPoint*> vpMPs = pMap->GetAllMapPoints();
        for(MapPoint* p : vpMPs) {
            if(p && !p->isBad() && p->mbFromLoadedMap) toMove.emplace_back(pMap, p);
        }
    }
    if(toMove.empty()) return;

    for(auto& item : toMove) {
        item.first->EraseMapPoint(item.second, false);
        pTarget->AddMapPoint(item.second);
    }
    LOGD("System::MigrateLoadedMapPoints 迁移 %d 个已加载地图点到地图 ID=%lu",
         (int)toMove.size(), pTarget->mnId);
    if(mpTracker) mpTracker->InvalidateRefCache();
}

mcv::Mat System::GetMapAlignedPose(const mcv::Mat &TcwSlam)
{
    return mpTracker ? mpTracker->GetMapAlignedPose(TcwSlam) : TcwSlam.clone();
}

int System::GetNumKeyFrames()
{
    int total = 0;
    for (Map* pMap : mvpMaps) {
        if (pMap) total += static_cast<int>(pMap->KeyFramesInMap());
    }
    return (total > 0) ? total : (mpMap ? static_cast<int>(mpMap->KeyFramesInMap()) : 0);
}

int System::GetNumMapPoints()
{
    int total = 0;
    for (Map* pMap : mvpMaps) {
        if (pMap) total += static_cast<int>(pMap->MapPointsInMap());
    }
    return (total > 0) ? total : (mpMap ? static_cast<int>(mpMap->MapPointsInMap()) : 0);
}

std::vector<MapPoint*> System::GetAllMapPoints()
{
    // 单子地图为常态，直接返回
    if (mvpMaps.size() <= 1) {
        Map* pOnly = mpMap ? mpMap : (mvpMaps.empty() ? nullptr : mvpMaps[0]);
        return pOnly ? pOnly->GetAllMapPoints() : std::vector<MapPoint*>();
    }

    // 聚合当前所有有效子地图中的地图点，确保切图后历史三维点云持续稳定呈现
    std::vector<MapPoint*> allPoints;
    std::unordered_set<MapPoint*> seen;
    seen.reserve(1024);
    for (Map* pMap : mvpMaps) {
        if (!pMap) continue;
        std::vector<MapPoint*> pts = pMap->GetAllMapPoints();
        for (MapPoint* p : pts) {
            if (p && !p->isBad() && seen.insert(p).second) {
                allPoints.push_back(p);
            }
        }
    }
    if (mpMap && seen.empty()) {
        return mpMap->GetAllMapPoints();
    }
    return allPoints;
}

void System::SaveMap(const std::string &filename, int maxMapPoints)
{
    // 二进制序列化：保存完整的KF和MP信息以提高重定位精度
    LOGD("保存地图: 开始保存地图到 %s (特征点上限=%d)", filename.c_str(), maxMapPoints);
    std::vector<KeyFrame*> vpKFs = mpMap->GetAllKeyFrames();
    std::vector<MapPoint*> vpMPs = mpMap->GetAllMapPoints();

    // 1. 过滤无效(null/bad)的关键帧与地图点
    uint32_t nKFs = 0;
    for(KeyFrame* pKF : vpKFs) {
        if(pKF && !pKF->isBad())
            ++nKFs;
    }

    std::vector<MapPoint*> vpValidMPs;
    vpValidMPs.reserve(vpMPs.size());
    for(MapPoint* pMP : vpMPs) {
        if(pMP && !pMP->isBad())
            vpValidMPs.push_back(pMP);
    }

    // 2. 将地图特征点按时间线排序（mnId递增：从早期旧点到晚期新点）
    std::sort(vpValidMPs.begin(), vpValidMPs.end(), [](MapPoint* a, MapPoint* b){
        return a->mnId < b->mnId;
    });

    // 3. 检查特征点数量是否超过上限；若超出，从早期到晚期时间线裁剪，优先保留最新点
    size_t totalValidMPs = vpValidMPs.size();
    if(maxMapPoints > 0 && totalValidMPs > static_cast<size_t>(maxMapPoints)) {
        size_t numToPrune = totalValidMPs - static_cast<size_t>(maxMapPoints);
        LOGD("保存地图: 有效特征点数=%zu 超过上限=%d，从早期时间线裁剪掉 %zu 个旧点，保留最新 %d 个点",
             totalValidMPs, maxMapPoints, numToPrune, maxMapPoints);
        vpValidMPs.erase(vpValidMPs.begin(), vpValidMPs.begin() + numToPrune);
    } else {
        LOGD("保存地图: 有效特征点数=%zu (未超上限 %d)", totalValidMPs, maxMapPoints);
    }

    std::ofstream ofs(filename, std::ios::binary);
    if(!ofs.is_open()){
        LOGE("保存地图: 无法打开文件 %s", filename.c_str());
        return;
    }
    const uint32_t magic = SYSTEM_MAP_FILE_MAGIC;
    const uint32_t version = SYSTEM_MAP_FILE_VERSION;
    ofs.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
    ofs.write(reinterpret_cast<const char*>(&version), sizeof(version));

    // 写入实际保存的关键帧与地图点数量（保证二进制序列化头准确）
    uint32_t nMPs = static_cast<uint32_t>(vpValidMPs.size());
    ofs.write(reinterpret_cast<const char*>(&nKFs), sizeof(nKFs));
    ofs.write(reinterpret_cast<const char*>(&nMPs), sizeof(nMPs));
    LOGD("保存地图: 实际写入 关键帧=%u 地图点=%u", nKFs, nMPs);

    // 地图点格式: [id][坐标 3浮点][描述符长度+数据][法向量 3浮点][最小距离][最大距离]
    for(MapPoint* pMP : vpValidMPs)
    {
        // 确保描述符存在以进行持久化
        if(!pMP->HasDescriptor()) pMP->ComputeDistinctiveDescriptors();
        uint32_t id = static_cast<uint32_t>(pMP->mnId);
        ofs.write(reinterpret_cast<const char*>(&id), sizeof(id));
        mcv::Point3f Pw;
        pMP->GetWorldPos(Pw);
        float xyz[3] = {Pw.x, Pw.y, Pw.z};
        ofs.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));

        // 描述符
        mcv::Mat desc = pMP->GetDescriptor();
        uint32_t dlen = (desc.empty()? 0u : static_cast<uint32_t>(desc.cols));
        ofs.write(reinterpret_cast<const char*>(&dlen), sizeof(dlen));
        if(dlen>0){
            ofs.write(reinterpret_cast<const char*>(desc.ptr<uint8_t>(0)), dlen);
        }
        // 法向量和深度范围
        mcv::Mat nrm = pMP->GetNormal();
        float n3[3] = {0,0,1};
        if(!nrm.empty()){ n3[0]=nrm.at<float>(0); n3[1]=nrm.at<float>(1); n3[2]=nrm.at<float>(2);}
        ofs.write(reinterpret_cast<const char*>(n3), sizeof(n3));
        float mind = pMP->GetMinDistanceInvariance();
        float maxd = pMP->GetMaxDistanceInvariance();
        ofs.write(reinterpret_cast<const char*>(&mind), sizeof(mind));
        ofs.write(reinterpret_cast<const char*>(&maxd), sizeof(maxd));
    }
    ofs.close();
    LOGD("保存地图: 完成写入 %s (KF=%u, MP=%u)", filename.c_str(), nKFs, nMPs);
}

bool System::LoadMap(const std::string &filename, int mapId, bool bAppend)
{
    LOGD("加载地图: %s (ID=%d, 追加=%d)", filename.c_str(), mapId, bAppend);
    std::ifstream ifs(filename, std::ios::binary);
    if(!ifs.is_open()){
        LOGE("加载地图: 无法打开文件 %s", filename.c_str());
        return false;
    }
    uint32_t magic=0, version=0;
    uint32_t nKFs=0, nMPs=0;
    if(!ifs.read(reinterpret_cast<char*>(&magic), sizeof(magic)) ||
       !ifs.read(reinterpret_cast<char*>(&version), sizeof(version)) ||
       !ifs.read(reinterpret_cast<char*>(&nKFs), sizeof(nKFs)) ||
       !ifs.read(reinterpret_cast<char*>(&nMPs), sizeof(nMPs))) {
        LOGE("加载地图: 文件头不完整");
        return false;
    }

    // 只支持MAP1格式
    if(magic != SYSTEM_MAP_FILE_MAGIC) {
        LOGE("加载地图: 无效的地图文件格式 (魔数=0x%08X)，只支持MAP1格式", magic);
        LOGE("加载地图: 请重新保存地图以使用MAP1格式");
        return false;
    }
    if(version != SYSTEM_MAP_FILE_VERSION) {
        LOGE("加载地图: 不支持的版本 v%u，只支持 v%u", version, SYSTEM_MAP_FILE_VERSION);
        return false;
    }
    LOGD("加载地图: 格式 MAP1 v%u", version);
    LOGD("加载地图: 关键帧=%u 地图点=%u", nKFs, nMPs);

    // 地图规模检查：超过上限时仅告警，仍继续加载
    const uint32_t MAX_KFS = SYSTEM_MAX_KFS_LOAD; // 最大关键帧数
    const uint32_t MAX_MPS = SYSTEM_MAX_MPS_LOAD; // 最大地图点数
    if(nKFs > MAX_KFS) {
        LOGE("加载地图: 地图过大！关键帧=%u 超过限制 %u，可能导致内存不足", nKFs, MAX_KFS);
        LOGD("加载地图: 建议：将地图分割或精简后再加载");
        // 但仍尝试加载，只是警告
    }
    if(nMPs > MAX_MPS) {
        LOGE("加载地图: 地图过大！地图点=%u 超过限制 %u，可能导致内存不足", nMPs, MAX_MPS);
        LOGD("加载地图: 建议：将地图分割或精简后再加载");
        // 但仍尝试加载，只是警告
    }

    // 先校验完整文件，避免损坏的地图影响当前地图，也避免新地图点与旧索引同时占用内存。
    constexpr uint32_t descriptorSize = HBSTTree::Matchable::raw_descriptor_size_bytes;
    struct StoredMapPoint {
        float xyz[3], normal[3], minDistance, maxDistance;
        uint32_t descriptorLength;
        uint8_t descriptor[descriptorSize];
    };
    std::deque<StoredMapPoint> loadedPoints;
    for(uint32_t i=0; i<nMPs; i++)
    {
        uint32_t savedId;
        loadedPoints.emplace_back();
        StoredMapPoint& point = loadedPoints.back();
        if(!ifs.read(reinterpret_cast<char*>(&savedId), sizeof(savedId)) ||
           !ifs.read(reinterpret_cast<char*>(point.xyz), sizeof(point.xyz)) ||
           !ifs.read(reinterpret_cast<char*>(&point.descriptorLength), sizeof(point.descriptorLength)) ||
           (point.descriptorLength != 0 && point.descriptorLength != descriptorSize) ||
           (point.descriptorLength != 0 && !ifs.read(reinterpret_cast<char*>(point.descriptor), sizeof(point.descriptor))) ||
           !ifs.read(reinterpret_cast<char*>(point.normal), sizeof(point.normal)) ||
           !ifs.read(reinterpret_cast<char*>(&point.minDistance), sizeof(point.minDistance)) ||
           !ifs.read(reinterpret_cast<char*>(&point.maxDistance), sizeof(point.maxDistance))) {
            LOGE("加载地图: 地图点 %u 的数据不完整或描述子大小无效", i);
            return false;
        }
    }
    mvpLoadedMapPoints.reserve((bAppend ? mvpLoadedMapPoints.size() : 0) + loadedPoints.size());

    if(!bAppend)
    {
        // 仅清除已加载地图点，保留当前扫描建立的点
        std::vector<MapPoint*> vpMPs = mpMap->GetAllMapPoints();
        int removedLoadedMPs = 0;
        for(MapPoint* pMP : vpMPs) {
            if(pMP && pMP->mbFromLoadedMap) {
                mpMap->EraseMapPoint(pMP);
                removedLoadedMPs++;
            }
        }

        if(removedLoadedMPs > 0) {
            LOGD("加载地图: 已清除旧的加载地图点=%d，保留当前扫描点", removedLoadedMPs);
        }

        // 清除旧的重定位缓存，但不清除跟踪状态
        if(mpTracker) {
            mpTracker->ClearRelocCache();
        }
        mvpLoadedMapPoints.clear();
    }

    // 不完全清空 KeyFrameDatabase，保留当前扫描建立的关键帧
    // mpKeyFrameDatabase->clear(); // 清空会丢失当前扫描建立的关键帧，故保留

    // 调整重定位配置以提高加载地图后的跟踪稳定性
    mpTracker->SetRelocConfig(SYSTEM_RELOC_CONFIG_TOP_K, SYSTEM_RELOC_CONFIG_MAX_CANDIDATES, SYSTEM_RELOC_CONFIG_MATCH_CHUNK, SYSTEM_RELOC_CONFIG_BG_SLEEP_US, SYSTEM_RELOC_CONFIG_MAX_BIND_INLIERS, SYSTEM_RELOC_CONFIG_MAX_PROJ_BINDS);

    while(!loadedPoints.empty())
    {
        StoredMapPoint& point = loadedPoints.front();
        mcv::Mat Pw = (mcv::Mat_<float>(3,1) << point.xyz[0], point.xyz[1], point.xyz[2]);
        std::unique_ptr<MapPoint> pMP(new MapPoint(Pw, mpMap));
        pMP->mbFromLoadedMap = true;
        pMP->SetMapId(mapId);
        if(point.descriptorLength != 0) {
            pMP->SetDescriptor(mcv::Mat(1, descriptorSize, MCV_8U, point.descriptor));
        }
        mcv::Mat nrm = (mcv::Mat_<float>(3,1) << point.normal[0], point.normal[1], point.normal[2]);
        pMP->SetNormalAndDepth(nrm, point.minDistance, point.maxDistance);

        // 保持发现比例为 1，避免刚加载的点被视为跟踪质量低。
        const int initialObservations = point.descriptorLength != 0 ? LOADED_MP_INIT_VISIBLE : LOADED_MP_INIT_VISIBLE_NO_DESC;
        pMP->IncreaseVisible(initialObservations);
        pMP->IncreaseFound(initialObservations);
        mpMap->AddMapPoint(pMP.get());
        mvpLoadedMapPoints.push_back(pMP.release());
        loadedPoints.pop_front();
    }

    // 验证加载的地图点
    {
        const std::vector<MapPoint*> vAll = mpMap->GetAllMapPoints();
        int cntLoaded=0, cntLoadedWithDesc=0, cntLoadedWithNormal=0;
        for(MapPoint* p : vAll){
            if(!p || p->isBad()) continue;
            if(p->mbFromLoadedMap){
                cntLoaded++;
                if(p->HasDescriptor()) cntLoadedWithDesc++;
                if(!p->GetNormal().empty()) cntLoadedWithNormal++;
            }
        }
        LOGD("加载地图: 点数=%d, 描述子=%d (%.1f%%), 法线=%d (%.1f%%)",
             cntLoaded, cntLoadedWithDesc,
             cntLoaded > 0 ? (100.0f * cntLoadedWithDesc / cntLoaded) : 0.0f,
             cntLoadedWithNormal,
             cntLoaded > 0 ? (100.0f * cntLoadedWithNormal / cntLoaded) : 0.0f);
    }

    // 标记重建参考缓存
    if(mpTracker){
        mpTracker->InvalidateRefCache();
        LOGD("加载地图: 参考缓存已标记重建");
    }

    // 确保仍处于SLAM建图模式（不是仅定位），继续正常扫描与建图
    if(mpTracker) mpTracker->InformOnlyTracking(false);
    if(mpLocalMapper) mpLocalMapper->ReleaseAll();

    LOGD("加载地图: 完成 KF=%lu MP=%lu",
         mpMap->KeyFramesInMap(), mpMap->MapPointsInMap());
    return true;
}

int System::GetCurrentMapId() {
    return mpTracker ? mpTracker->GetCurrentMapId() : 0;
}

bool System::IsLocalMappingIdle()
{
    return mpLocalMapper && mpLocalMapper->IsIdle();
}

} // namespace ORB_SLAM2