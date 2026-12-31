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

#ifndef TRACKING_H
#define TRACKING_H

#include "mcv/mcv.h"

#include"FrameDrawer.h"
#include"Map.h"
#include"LocalMapping.h"
#include"LoopClosing.h"
#include"Frame.h"
#include"KeyFrameDatabase.h"
#include"ORBextractor.h"
#include "Initializer.h"
#include "System.h"
#include "Config.h"

#include <deque>

#include <mutex>
#include <memory>
#include <thread>
#include <atomic>
#include <condition_variable>
#include <chrono>

namespace ORB_SLAM2
{

class FrameDrawer;
class Map;
class LocalMapping;
class LoopClosing;
class System;

class Tracking
{

public:
    ~Tracking();
    Tracking(System* pSys, FrameDrawer* pFrameDrawer, Map* pMap,
             KeyFrameDatabase* pKFDB, const string &strSettingPath, const int sensor);

    // 预处理输入并调用Track()。提取特征并执行单目处理。
    mcv::Mat GrabImageMonocular(const mcv::Mat &im, const double &timestamp);

    void SetLocalMapper(LocalMapping* pLocalMapper);
    void SetLoopClosing(LoopClosing* pLoopClosing);
    void SetMap(Map* pMap);

    // 焦距应相似，否则投影尺度预测会失败；PredictScale 需考虑焦距差异
    void UpdateCalibration(float fx, float fy, float cx, float cy);

    // 仅定位不建图时启用
    void InformOnlyTracking(const bool &flag);

    // 后台全局重定位线程控制
    void StartGlobalRelocThread();
    void StopGlobalRelocThread();
    // 后台重定位线程已消费最新帧快照且无待处理工作（离线回放的同步模式用）
    bool IsRelocIdle() const;

    // 对齐工具
    bool HasMapAlignment() const { return mbHaveMapAlign.load(std::memory_order_relaxed); }
    void ClearMapAlignment();
    void ClearRelocCache();
    mcv::Mat GetMapAlignedPose(const mcv::Mat &TcwSlam, mcv::Mat* localModel = nullptr);
    bool HasLoadedMapData() const;
    // 读取对齐置信度（供UI显示）
    float GetAlignConfidence() const {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        return mAlignConfidence;
    }
    // 背景匹配分数（0-1），即使未完成PnP也能反映进入目标区域的可能性
    float GetRelocMatchScore() const { return mRelocMatchScore.load(); }

    // 为加载的地图点构建/重建缓存的参考描述符
    void BuildLoadedRefCache();

    // 标记参考缓存失效并唤醒后台重定位线程异步重建。
    void InvalidateRefCache();

    // 后台重定位的运行时配置
    void SetRelocConfig(int topKWords, int maxCandidates, int matchChunk, int bgSleepUs,
                        int maxBindInliers, int maxProjBinds);

    // 获取当前激活的地图ID
    int GetCurrentMapId() const { return mnCurrentMapId; }

    // 跟踪状态
    enum eTrackingState{
        SYSTEM_NOT_READY=-1,
        NO_IMAGES_YET=0,
        NOT_INITIALIZED=1,
        OK=2,
        LOST=3
    };

    // 当前激活的地图ID
    std::atomic<int> mnCurrentMapId;

    // 跟踪模式：跟踪线程写，后台重定位线程读，须为原子量
    std::atomic<eTrackingState> mState;
    eTrackingState mLastProcessedState;

    // 输入传感器
    int mSensor;

    // 当前帧
    Frame mCurrentFrame;
    mcv::Mat mImGray;
    mcv::Mat mLastImGray;

    // 初始化变量（单目）
    std::vector<int> mvIniMatches;
    std::vector<mcv::Point2f> mvbPrevMatched;
    std::vector<mcv::Point3f> mvIniP3D;
    Frame mInitialFrame;

    // 保存每帧的参考关键帧与相对变换，用于结束时恢复完整相机轨迹
    list<mcv::Mat> mlRelativeFramePoses;
    list<KeyFrame*> mlpReferences;
    list<double> mlFrameTimes;
    list<bool> mlbLost;

    // 局部建图停用且仅执行定位时为 true
    bool mbOnlyTracking;

    // 重置函数
    void Reset();

    // 仅清除跟踪状态而不清除地图
    void ClearTrackingState();

    // 创建新子地图前仅清除跟踪线程内部运行时状态
    void PrepareForNewMap();

    // 切换地图时清空旧地图的重定位与对齐缓存，调用点位于 StopGlobalRelocThread 与 SwitchToMap 之间。
    void ClearRelocCacheForMapSwitch();

protected:
    // 仅由跟踪线程在选定地图后更新平滑对齐变换。
    void SmoothAlignmentLocked(const mcv::Mat& transform, float scale, int inliers, float confidence);

    // 主跟踪函数。它与输入传感器无关。
    void Track();

    // 单目的地图初始化
    void MonocularInitialization();
    void CreateInitialMapMonocular();

    void CheckReplacedInLastFrame();
    bool TrackReferenceKeyFrame();
    void UpdateLastFrame();
    bool TrackWithMotionModel();

    bool Relocalization();

    void UpdateLocalMap();
    void UpdateLocalPoints();
    void UpdateLocalKeyFrames();

    bool TrackLocalMap();
    void SearchLocalPoints();

    bool NeedNewKeyFrame();
    void CreateNewKeyFrame();

    // 与实时SLAM解耦的重型全局匹配循环
    void GlobalRelocLoop(int sessionId);
    // 从快照投影加载的地图点并绑定到当前帧
    void BindLoadedMapPointsUsingSnapshots();

    // 在仅执行定位且无地图匹配时做视觉里程计，系统尝试重定位恢复零漂移定位。
    bool mbVO;

    // 其他线程指针
    LocalMapping* mpLocalMapper = nullptr;
    LoopClosing* mpLoopClosing = nullptr;

    // ORB 特征提取器与关键帧数据库
    std::unique_ptr<ORBextractor> mpORBextractorLeft;
    std::unique_ptr<ORBextractor> mpIniORBextractor;

    KeyFrameDatabase* mpKeyFrameDB;

    // 初始化（仅用于单目）
    std::unique_ptr<Initializer> mpInitializer;
    // 备用相位参考：主参考失配后延迟一帧建立，兼容不同帧率/采样相位
    std::unique_ptr<Initializer> mpInitializerBackup;
    Frame mInitialBackupFrame;
    std::vector<int> mvIniMatchesBackup;
    std::vector<mcv::Point2f> mvbPrevMatchedBackup;
    std::vector<mcv::Point3f> mvIniP3DBackup;
    bool mbBackupPending = false;
    double mLastInitAttemptTime; // 上次尝试初始化的时间戳，用于限频

    // 局部地图
    KeyFrame* mpReferenceKF = nullptr;
    std::vector<KeyFrame*> mvpLocalKeyFrames;
    std::vector<MapPoint*> mvpLocalMapPoints;

    // 系统
    System* mpSystem;

    // 绘制器
    FrameDrawer* mpFrameDrawer;

    // 地图
    Map* mpMap;

    // 校准矩阵
    mcv::Mat mK;
    mcv::Mat mDistCoef;
    float mbf;

    // 新关键帧规则（根据fps）
    int mMinFrames;
    int mMaxFrames;

    // 当前帧中的匹配数
    int mnMatchesInliers = 0;
    int mnLocalMatchesInliers = 0; // 本地实时扫描建立的内点数
    int mnLoadedMapInliers = 0; // 来自已加载地图的内点数

    // 上一帧、关键帧和重定位信息
    KeyFrame* mpLastKeyFrame = nullptr;
    Frame mLastFrame;
    unsigned int mnLastKeyFrameId = 0;
    unsigned int mnLastRelocFrameId;

    // 运动模型
    mcv::Mat mVelocity;

    // 颜色顺序（true RGB，false BGR，如果是灰度图则忽略）
    bool mbRGB;

    list<MapPoint*> mlpTemporalPoints;

    // 后台全局重定位状态
    std::thread* mptGlobalReloc = nullptr;
    std::atomic<bool> mbRelocThreadStop{false};
    std::atomic<int> mRelocThreadSessionId{0};
    // 后台重定位线程正在处理一轮快照（含缓存构建与匹配）
    std::atomic<bool> mbRelocBusy{false};
    mutable std::mutex mMutexReloc;
    std::condition_variable mCvReloc; // 重定位唤醒条件变量，由生命周期事件触发
    mcv::Mat mLastDesc; // 描述符快照
    std::vector<mcv::KeyPoint> mLastKeysUn; // 关键点快照
    int mLastN = 0;
    double mLastTimestamp = 0.0;
    mcv::Mat mLastTcwSlam; // 当前SLAM位姿快照
    mcv::Mat mLastCalibration;
    std::vector<float> mLastSlamDepth; // 每个关键点对应的 SLAM 地图点在相机系下的深度（无则为 0），用于估计与加载地图的尺度比
    // 快照版本号（生产-消费）
    std::atomic<unsigned long long> mSnapSeqProduced{0ULL};
    std::atomic<unsigned long long> mSnapSeqConsumed{0ULL};

    // 从SLAM世界到加载地图世界的稳定对齐。
    // 加载地图世界到(按 mAlignScale 放大后的)SLAM 世界的 4x4 刚体变换；地图帧位姿 = [R | s*t] 的 SLAM 位姿右乘该矩阵
    mcv::Mat mT_slam_from_map;
    // 尺度系数：SLAM 长度乘以该值得到加载地图长度（单目每次初始化的尺度都不同）
    float mAlignScale = 1.0f;
    // 由 SLAM 线程写、binder/GL 线程读（HasMapAlignment），须保持原子量
    std::atomic<bool> mbHaveMapAlign{false};
    float mAlignConfidence = 0.0f;
    double mLastAlignTs = 0.0;
    std::atomic<float> mRelocMatchScore{0.0f};

    // 平滑对齐更新机制：使用EMA（指数移动平均）
    mcv::Mat mSmoothedT_slam_from_map; // 平滑后的对齐变换
    int mAlignUpdateCount = 0; // 对齐更新计数

    // 为加载的地图点缓存的参考描述符（用于后台匹配）
    mcv::Mat mRefDesc; // 描述符行
    // 缓存主体为不可变快照的 shared_ptr，读端仅在锁内拷贝指针
    std::shared_ptr<const std::vector<MapPoint*>> mpRefIdxToMP;
    size_t mRefCachedMPCount = 0;
    double mRefLastBuildTs = 0.0;
    // 重建节流：由地图点增量或关键帧增量驱动重建
    long long mRefLastBuildMPCount = 0;
    long long mRefLastBuildKFCount = 0;
    std::atomic<bool> mRefBuilding{false};
    // 缓存失效请求标志：主线程置位，后台重定位线程消费并重建
    std::atomic<bool> mRefCacheDirty{false};
    // HBST树：用于代替词袋倒排索引加速背景重定位匹配
    std::shared_ptr<HBSTTree> mpRefTree;
    // 加载地图点的不可变快照，跨线程读取不加锁
    struct RefMPSnapshot {
        mcv::Point3f Pw;
        int mapId = 0;
    };
    std::shared_ptr<const std::vector<RefMPSnapshot>> mpRefSnapshots;
    // 参考缓存是否由已加载地图点构成（受 mMutexReloc 保护）；为 false 时缓存只供丢失后的降级重定位使用
    bool mRefHasLoaded = false;

    // 简单的3D网格索引
    struct LoadedMapGrid {
        float minX=0, maxX=0, minY=0, maxY=0, minZ=0, maxZ=0;
        float cellSize = LOADED_MAP_GRID_CELL_SIZE;
        int nCols=0, nRows=0, nSlices=0;
        std::vector<std::vector<int>> cells;

        void Clear() { cells.clear(); nCols = nRows = nSlices = 0; }
        // 构建网格
        void Build(const std::vector<RefMPSnapshot>& snaps, float size = LOADED_MAP_GRID_CELL_SIZE);
        // 获取包围盒内的候选点，不做球形过滤，返回整个矩形区域
        void GetCandidatesInBBox(const mcv::Point3f& center, float radius, std::vector<int>& outIndices) const;
        // 获取包围盒内的候选点（精确圆形过滤）
        void GetCandidatesInSphere(const mcv::Point3f& center, float radius,
                                  const std::vector<RefMPSnapshot>& snaps,
                                  std::vector<int>& outIndices) const;
    };
    LoadedMapGrid mRefGrid;

    // 失败滞后
    int mConsecutiveFail = 0;
    int mConsecutiveLostFrames = 0;

    // 异步重定位结果缓冲区（仅对齐）
    struct RelocAlignResult{
        mcv::Mat T_slam_from_map; // 加载地图世界到放大后 SLAM 世界的 4x4 刚体变换
        float scale = 1.0f;       // SLAM 世界到加载地图尺度的放大系数
        int inliers = 0;
        float confidence = 0.0f;
        double ts = 0.0;
        unsigned long long seq = 0ULL;
        int mapId = 0;
    };
    mutable std::mutex mMutexRelocBuf;
    RelocAlignResult mRelocBuf; // 由后台重定位线程产生
    unsigned long long mRelocSeqProduced = 0ULL;
    unsigned long long mRelocSeqConsumed = 0ULL;

    void PublishRelocAlignment(const mcv::Mat &TslamFromMap, float scale, int inliers, float conf, double ts, int mapId);
    bool TryConsumeRelocAlignment(RelocAlignResult &out);

    // 配置旋钮
    int mCfgTopKWords = SYSTEM_RELOC_CONFIG_TOP_K;
    int mCfgMaxCandidates = SYSTEM_RELOC_CONFIG_MAX_CANDIDATES;
    int mCfgMatchChunk = SYSTEM_RELOC_CONFIG_MATCH_CHUNK;
    int mCfgMaxBindInliers = SYSTEM_RELOC_CONFIG_MAX_BIND_INLIERS;
    int mCfgMaxProjBinds = SYSTEM_RELOC_CONFIG_MAX_PROJ_BINDS;
    // 重定位冷却，匹配度低时跳过完整 PnP
    std::atomic<int> mRelocCooldownFrames{0};

    int mPendingMapId = -1;
    int mPendingMapCount = 0;
    RelocAlignResult mPendingAlign;
    int mMapSwitchCooldownFrames = 0;
    int mNoCurMapLoadedInliersFrames = 0;
    int mLastAcceptedAlignInliers = 0;

    // 最近一次跟踪的内点数（原子变量，供后台线程读取）
    std::atomic<int> mLastTrackingInliers{0};
    // 最近一次跟踪状态（供后台线程判断是否需要运行）
    std::atomic<bool> mTrackingOK{false};
    // 后台线程上次运行时间戳
    std::chrono::steady_clock::time_point mLastBgRunTime;

    // 重试计数器
    int mRefCacheRetryCount = 0;

    // 最近一次成功触发 CreateNewMap 时的当前帧 id，用于做冷却限频。
    unsigned int mLastNewMapFrameId = 0;

    // 动态搜索半径，按跟踪状态在三档常量间切换
    float mDynamicSearchTh = TRACKING_LOCAL_SEARCH_TH;
};

} // namespace ORB_SLAM2

#endif // TRACKING_H