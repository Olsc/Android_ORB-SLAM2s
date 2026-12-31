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

#ifndef MAP_H
#define MAP_H

#include "IdOrder.h"
#include "IdOrder.h"
#include "MapPoint.h"
#include "KeyFrame.h"
#include <set>

#include <mutex>

namespace ORB_SLAM2
{

class MapPoint;
class KeyFrame;

class Map
{
public:
    Map();

    void OwnPendingKeyFrame(KeyFrame* pKF);
    void AddKeyFrame(KeyFrame* pKF);
    void AddMapPoint(MapPoint* pMP);
    void EraseMapPoint(MapPoint* pMP, bool bDelete = false);
    void EraseKeyFrame(KeyFrame* pKF, bool bDelete = false);
    void SetReferenceMapPoints(const std::vector<MapPoint*> &vpMPs);
    void InformNewBigChange();
    int GetLastBigChangeIdx();

    std::vector<KeyFrame*> GetAllKeyFrames();
    std::vector<MapPoint*> GetAllMapPoints();
    std::vector<MapPoint*> GetReferenceMapPoints();

    long unsigned int MapPointsInMap();
    long unsigned  KeyFramesInMap();

    long unsigned int GetMaxKFid();

    void clear();

    ~Map();

    long unsigned int mnId = 0; // 地图ID，用于多地图管理

    // 获取已加载地图点的数量（供GlobalRelocLoop节流使用）
    long unsigned int GetLoadedMapMPCount();

    // 非加载（本次会话自建）的地图点数量，供数量上限检查使用
    long unsigned int SelfBuiltMapPointsInMap();

    std::vector<KeyFrame*> mvpKeyFrameOrigins;

    std::mutex mMutexMapUpdate;

    // 串行化点的创建，防止多线程并发分配重复 ID
    std::mutex mMutexPointCreation;

protected:
    MapPointSet mspMapPoints;
    KeyFrameSet mspKeyFrames;
    KeyFrameSet mspPendingKeyFrames;

    // 回收站：存储已被移除但尚未释放内存的指针，防止野指针崩溃
    MapPointSet mspMapPointsTrash;
    KeyFrameSet mspKeyFramesTrash;

    std::vector<MapPoint*> mvpReferenceMapPoints;

    long unsigned int mnMaxKFid;

    // mspMapPoints 中加载点的数量，随插入与移除增量维护
    long unsigned int mnLoadedMPs = 0;

    // 地图结构变化相关的索引（闭环、全局 BA）
    int mnBigChangeIdx;

    std::mutex mMutexMap;
};

} // namespace ORB_SLAM2

#endif // MAP_H