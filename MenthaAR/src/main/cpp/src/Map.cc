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

#include "Map.h"
#include "Common.h"
#include "MapPoint.h"
#include "KeyFrame.h"
#include <mutex>
#include <vector>
#include <map>
#include <mutex>

using namespace std;

namespace ORB_SLAM2
{

Map::Map():mnMaxKFid(0),mnBigChangeIdx(0)
{
}

Map::~Map()
{
    // 此时 SLAM 线程已全部 join，可直接释放残留对象与回收站
    for(auto p : mspMapPoints) delete p;
    for(auto p : mspKeyFrames) delete p;
    for(auto p : mspPendingKeyFrames) delete p;
    for(auto p : mspMapPointsTrash) delete p;
    for(auto p : mspKeyFramesTrash) delete p;
}

// 跟踪线程创建的关键帧在建图线程发布前也需要所有者，避免清队列时泄漏。
void Map::OwnPendingKeyFrame(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutexMap);
    mspPendingKeyFrames.insert(pKF);
}

void Map::AddKeyFrame(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutexMap);
    mspPendingKeyFrames.erase(pKF);
    mspKeyFrames.insert(pKF);
    if(pKF->mnId>mnMaxKFid)
        mnMaxKFid=pKF->mnId;
}

void Map::AddMapPoint(MapPoint *pMP)
{
    unique_lock<mutex> lock(mMutexMap);
    // 加载点迁移在后台任务退出后进行，后续剔除必须通知新所有者。
    if (pMP->mbFromLoadedMap) pMP->mpMap = this;
    if(mspMapPoints.insert(pMP).second && pMP->mbFromLoadedMap)
        mnLoadedMPs++;
}

void Map::EraseMapPoint(MapPoint *pMP, bool bDelete)
{
    unique_lock<mutex> lock(mMutexMap);
    if (!mspMapPoints.erase(pMP)) return;
    if(pMP->mbFromLoadedMap)
        mnLoadedMPs--;

    if (bDelete) {
        // 将废弃的 MapPoint 放入回收站，等待 Map::clear() 统一释放
        mspMapPointsTrash.insert(pMP);
    } else if (pMP->mbFromLoadedMap) {
        // 旧图会被重置或逐出，保留其观测会让已加载点指向已释放的关键帧。
        lock.unlock();
        pMP->DetachLoadedObservations();
    }
}

void Map::EraseKeyFrame(KeyFrame *pKF, bool bDelete)
{
    unique_lock<mutex> lock(mMutexMap);
    if (!mspKeyFrames.erase(pKF) && !mspPendingKeyFrames.erase(pKF)) return;

    if (bDelete) {
        // 将废弃的 KeyFrame 放入回收站，等待 Map::clear() 统一释放
        mspKeyFramesTrash.insert(pKF);
    }
}

void Map::SetReferenceMapPoints(const vector<MapPoint *> &vpMPs)
{
    unique_lock<mutex> lock(mMutexMap);
    mvpReferenceMapPoints = vpMPs;
}

void Map::InformNewBigChange()
{
    unique_lock<mutex> lock(mMutexMap);
    mnBigChangeIdx++;
}

int Map::GetLastBigChangeIdx()
{
    unique_lock<mutex> lock(mMutexMap);
    return mnBigChangeIdx;
}

vector<KeyFrame*> Map::GetAllKeyFrames()
{
    unique_lock<mutex> lock(mMutexMap);
    return vector<KeyFrame*>(mspKeyFrames.begin(),mspKeyFrames.end());
}

vector<MapPoint*> Map::GetAllMapPoints()
{
    unique_lock<mutex> lock(mMutexMap);
    return vector<MapPoint*>(mspMapPoints.begin(),mspMapPoints.end());
}

long unsigned int Map::MapPointsInMap()
{
    unique_lock<mutex> lock(mMutexMap);
    return mspMapPoints.size();
}

long unsigned int Map::KeyFramesInMap()
{
    unique_lock<mutex> lock(mMutexMap);
    return mspKeyFrames.size();
}

vector<MapPoint*> Map::GetReferenceMapPoints()
{
    unique_lock<mutex> lock(mMutexMap);
    return mvpReferenceMapPoints;
}

long unsigned int Map::GetMaxKFid()
{
    unique_lock<mutex> lock(mMutexMap);
    return mnMaxKFid;
}

void Map::clear()
{
    // 先把数据移到锁外再删除
    MapPointSet spMP;
    KeyFrameSet spKF;
    MapPointSet spMPTrash;
    KeyFrameSet spKFTrash;

    {
        unique_lock<mutex> lock(mMutexMap);

        mspMapPoints.swap(spMP);
        mspKeyFrames.swap(spKF);
        spKF.insert(mspPendingKeyFrames.begin(), mspPendingKeyFrames.end());
        mspPendingKeyFrames.clear();
        mspMapPointsTrash.swap(spMPTrash);
        mspKeyFramesTrash.swap(spKFTrash);

        mnMaxKFid = 0;
        mnLoadedMPs = 0;
        mvpReferenceMapPoints.clear();
        mvpKeyFrameOrigins.clear();

        // 增加变化索引
        mnBigChangeIdx++;
    }

    // SetNotErase 只阻止 SetBadFlag，不阻止直接 delete
    bool bKFInUse = false;
    for(auto p : spKF)
    {
        if(p && p->IsNotErase()) { bKFInUse = true; break; }
    }
    if(!bKFInUse)
    {
        for(auto p : spKFTrash)
        {
            if(p && p->IsNotErase()) { bKFInUse = true; break; }
        }
    }

    if(bKFInUse)
    {
        LOGD("地图清理: 检测到使用中的关键帧，本轮对象延后释放");
        unique_lock<mutex> lock(mMutexMap);
        mspMapPointsTrash.insert(spMPTrash.begin(), spMPTrash.end());
        mspMapPointsTrash.insert(spMP.begin(), spMP.end());
        mspKeyFramesTrash.insert(spKF.begin(), spKF.end());
        mspKeyFramesTrash.insert(spKFTrash.begin(), spKFTrash.end());
        return;
    }

    // 在锁外逐个释放内存
    for(auto p : spMPTrash) delete p;
    for(auto p : spMP) delete p;
    for(auto p : spKF) delete p;
    for(auto p : spKFTrash) delete p;
}

} // namespace ORB_SLAM2

long unsigned int ORB_SLAM2::Map::GetLoadedMapMPCount()
{
    // 坏点在 SetBadFlag 中随即从集合移除，所以集合内的加载点计数即有效加载点数
    unique_lock<mutex> lock(mMutexMap);
    return mnLoadedMPs;
}

long unsigned int ORB_SLAM2::Map::SelfBuiltMapPointsInMap()
{
    unique_lock<mutex> lock(mMutexMap);
    return mspMapPoints.size() - mnLoadedMPs;
}