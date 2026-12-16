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

#ifndef KEYFRAME_H
#define KEYFRAME_H

#include "IdOrder.h"
#include "IdOrder.h"
#include "MapPoint.h"
#include "HBSTTypes.h"
#include "ORBextractor.h"
#include "Frame.h"
#include "KeyFrameDatabase.h"

#include <mutex>
#include <atomic>

namespace ORB_SLAM2
{

class Map;
class MapPoint;
class Frame;
class KeyFrameDatabase;
class ORBmatcher;

class KeyFrame
{
    friend class ORBmatcher;
public:
    KeyFrame(Frame &F, Map* pMap, KeyFrameDatabase* pKFDB);

    Map* GetMap() const { return mpMap; }

    // 姿态函数
    void SetPose(const mcv::Mat &Tcw);
    mcv::Mat GetPose();
    mcv::Mat GetPoseInverse();
    mcv::Mat GetCameraCenter();
    void GetCameraCenter(mcv::Point3f& out);

    mcv::Mat GetRotation();
    mcv::Mat GetTranslation();

    void GetPose(float out[16]); // 4x4 行优先
    void GetPoseInverse(float out[16]); // 4x4 行优先
    void GetRotation(float out[9]); // 3x3 行优先
    void GetTranslation(float out[3]);

    // 共视图函数
    void AddConnection(KeyFrame* pKF, const int &weight);
    void EraseConnection(KeyFrame* pKF);
    void UpdateConnections();
    void UpdateBestCovisibles();
    KeyFrameSet GetConnectedKeyFrames();
    std::vector<KeyFrame* > GetVectorCovisibleKeyFrames();
    std::vector<KeyFrame*> GetBestCovisibilityKeyFrames(const int &count);
    std::vector<KeyFrame*> GetCovisiblesByWeight(const int &w);
    int GetWeight(KeyFrame* pKF);

    // 生成树函数
    void AddChild(KeyFrame* pKF);
    void EraseChild(KeyFrame* pKF);
    void ChangeParent(KeyFrame* pKF);
    KeyFrameSet GetChilds();
    void GetChilds(std::vector<KeyFrame*>& vOutChilds);
    KeyFrame* GetParent();
    bool hasChild(KeyFrame* pKF);

    // 回环边
    void AddLoopEdge(KeyFrame* pKF);
    KeyFrameSet GetLoopEdges();

    // 地图点观测函数
    void AddMapPoint(MapPoint* pMP, const size_t &idx);
    void EraseMapPointMatch(const size_t &idx);
    void EraseMapPointMatch(MapPoint* pMP);
    void ReplaceMapPointMatch(const size_t &idx, MapPoint* pMP);
    MapPointSet GetMapPoints();
    std::vector<MapPoint*> GetMapPointMatches();
    // 将本关键帧的观测点追加到调用方缓冲
    void AppendMapPointMatches(std::vector<MapPoint*>& out);
    int TrackedMapPoints(const int &minObs);
    MapPoint* GetMapPoint(const size_t &idx);

    // 关键点函数
    std::vector<size_t> GetFeaturesInArea(const float &x, const float  &y, const float  &r) const;
    void GetFeaturesInArea(const float &x, const float  &y, const float  &r,
                           std::vector<size_t> &vIndices) const;
    mcv::Mat UnprojectStereo(int i);

    // 图像
    bool IsInImage(const float &x, const float &y) const;

    // 启用/禁用坏标志更改
    void SetNotErase();
    void SetErase();
    // 是否正被其它线程持有（回环线程取出后置位），持有期间不得直接释放
    bool IsNotErase();

    // 设置/检查坏标志
    void SetBadFlag();
    bool isBad();

    bool IsOrigin() const { return mbIsOrigin || mnId == 0; }
    void SetOrigin(bool bOrigin) { mbIsOrigin = bOrigin; }

    // 计算场景深度（q=2中位数）。用于单目。
    float ComputeSceneMedianDepth(const int q);

    static bool weightComp( int a, int b){
        return a>b;
    }

    static bool lId(KeyFrame* pKF1, KeyFrame* pKF2){
        return pKF1->mnId<pKF2->mnId;
    }

// 以下变量仅由一个线程访问或从不更改。
public:

    static long unsigned int nNextId;
    long unsigned int mnId;
    const long unsigned int mnFrameId;

    const double mTimeStamp;

    // 网格（用于加速特征匹配）
    const int mnGridCols;
    const int mnGridRows;
    const float mfGridElementWidthInv;
    const float mfGridElementHeightInv;

    // 跟踪使用的变量
    long unsigned int mnTrackReferenceForFrame;
    long unsigned int mnFuseTargetForKF;
    // 跟踪线程共视投票：本帧序号与票数（只由跟踪线程读写）
    long unsigned int mnTrackVoteFrame;
    int mnTrackVotes;

    // 局部建图使用的变量
    long unsigned int mnBALocalForKF;
    long unsigned int mnBAFixedForKF;

    // 关键帧数据库使用的变量
    long unsigned int mnLoopQuery;
    int mnLoopWords;
    float mLoopScore = 0.0f;
    long unsigned int mnRelocQuery;
    int mnRelocWords;
    float mRelocScore = 0.0f;

    // 回环闭合使用的变量
    mcv::Mat mTcwGBA;
    mcv::Mat mTcwBefGBA;
    long unsigned int mnBAGlobalForKF;

    // 标定参数
    const float fx, fy, cx, cy, invfx, invfy, mbf, mb;

    // 关键点数量
    const int N;

    // 关键点和描述子（全部通过索引关联）
    const std::vector<mcv::KeyPoint> mvKeys;
    const std::vector<mcv::KeyPoint> mvKeysUn;
    const mcv::Mat mDescriptors;

    // HBST树缓存，用于快速匹配
    std::shared_ptr<HBSTTree> mpTree;
    std::shared_ptr<HBSTTree> GetHBSTTree();

    // 相对于父节点的姿态（在激活坏标志时计算）
    mcv::Mat mTcp;

    // 尺度
    const int mnScaleLevels;
    const float mfScaleFactor;
    const float mfLogScaleFactor;
    const std::vector<float> mvScaleFactors;
    const std::vector<float> mvLevelSigma2;
    const std::vector<float> mvInvLevelSigma2;

    // 图像边界和标定
    const float mnMinX;
    const float mnMinY;
    const float mnMaxX;
    const float mnMaxY;
    const mcv::Mat mK;

protected:

    // SE3姿态和相机中心
    mcv::Mat Tcw;
    mcv::Mat Twc;
    mcv::Mat Ow;

    // 与关键点关联的地图点
    std::vector<MapPoint*> mvpMapPoints;

    // 数据库
    KeyFrameDatabase* mpKeyFrameDB;

    // CSR 网格（与 Frame 相同布局）：单元格 c = ix*FRAME_GRID_ROWS+iy 的索引区间为 [mGridStart[c], mGridStart[c+1])
    std::vector<int> mGridStart;
    std::vector<size_t> mGridIdx;

    KeyFrameMap<int> mConnectedKeyFrameWeights;
    std::vector<KeyFrame*> mvpOrderedConnectedKeyFrames;
    std::vector<int> mvOrderedWeights;

    // 生成树和回环边
    bool mbFirstConnection;
    KeyFrame* mpParent;
    KeyFrameSet mspChildrens;
    KeyFrameSet mspLoopEdges;

    // 坏标志
    bool mbNotErase;
    bool mbToBeErased;
    std::atomic<bool> mbBad;
    bool mbIsOrigin;

    float mHalfBaseline; // 仅用于可视化

    Map* mpMap;

    std::mutex mMutexPose;
    std::mutex mMutexConnections;
    std::mutex mMutexFeatures;
};

} // namespace ORB_SLAM2

#endif // KEYFRAME_H