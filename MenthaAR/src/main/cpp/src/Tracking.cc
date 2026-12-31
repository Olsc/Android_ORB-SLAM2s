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
#include "Tracking.h"
#include "ORBmatcher.h"
#include "FrameDrawer.h"
#include "Converter.h"
#include "Map.h"
#include "Initializer.h"
#include "Optimizer.h"
#include "PnPsolver.h"
#include "MenthaProfiler.h"
#include "mcv/mcv.h"
#include "mcv/imgproc.h"
#include <iostream>
#include <mutex>
#include <chrono>
#include <unordered_set>
#include <future>
#include <unordered_map>
#include <numeric>
#include <thread>
#include <chrono>

#ifndef _WIN32
#include <unistd.h>
#endif

// 轻量级投影工具
static inline void ProjectPwWithRTK(const float R[9], const float t[3],
                                    const mcv::Point3f &Pw,
                                    float fx, float fy, float cx, float cy,
                                    float &u, float &v, float &Z)
{
    // Pc = R * Pw + t
    const float X = R[0] * Pw.x + R[1] * Pw.y + R[2] * Pw.z + t[0];
    const float Y = R[3] * Pw.x + R[4] * Pw.y + R[5] * Pw.z + t[1];
    Z = R[6] * Pw.x + R[7] * Pw.y + R[8] * Pw.z + t[2];

    if (Z > 0.0f)
    {
        const float invZ = 1.0f / Z;
        u = fx * X * invZ + cx;
        v = fy * Y * invZ + cy;
    }
    else
    {
        u = v = -1e10f;
    }
}

// 把 SLAM 世界下的位姿（世界到相机或世界到平面）换算到加载地图世界：先按尺度放大平移，再右乘地图到 SLAM 的刚体变换
static mcv::Mat ComposeAligned(const mcv::Mat &X, const mcv::Mat &S, float s)
{
    mcv::Mat Xs = X.clone();
    if(s != 1.0f)
    {
        for(int r = 0; r < 3; ++r)
            Xs.at<float>(r, 3) *= s;
    }
    return Xs * S;
}

// ComposeAligned 的逆运算。先消去右侧刚体变换，再还原相机平移的单位。
static mcv::Mat LocalPoseFromMap(const mcv::Mat& mapPose, const mcv::Mat& alignment, float scale)
{
    if (alignment.empty() || !(scale > 0.f) || !std::isfinite(scale)) return {};
    mcv::Mat pose = mapPose * alignment.inv();
    for (int r = 0; r < 3; ++r) {
        pose.at<float>(r,3) /= scale;
        for (int c = 0; c < 4; ++c)
            if (!std::isfinite(pose.at<float>(r,c))) return {};
    }
    return pose;
}

// 用同一内点集的配对深度比值中位数估计加载地图与 SLAM 的尺度。
static bool EstimateAlignScale(const mcv::Mat &Rcw, const mcv::Mat &tcw,
                               const std::vector<mcv::Point3f> &pts3d, const std::vector<int> &qIdx,
                               const std::vector<int> &inliers, const std::vector<float> &slamDepth,
                               float &scale)
{
    const double r20 = Rcw.at<double>(2,0), r21 = Rcw.at<double>(2,1), r22 = Rcw.at<double>(2,2), t2 = tcw.at<double>(2);
    std::vector<float> ratios; ratios.reserve(inliers.size());
    for(int idx : inliers)
    {
        if(idx < 0 || idx >= (int)pts3d.size() || idx >= (int)qIdx.size()) continue;
        const float zm = (float)(r20 * pts3d[idx].x + r21 * pts3d[idx].y + r22 * pts3d[idx].z + t2);
        if (!(zm > 1e-6f) || !std::isfinite(zm)) continue;
        const int q = qIdx[idx];
        if(q < 0 || q >= (int)slamDepth.size()) continue;
        const float zs = slamDepth[q];
        if (!(zs > 1e-6f) || !std::isfinite(zs)) continue;
        const float ratio = zm/zs;
        if (ratio > 0 && std::isfinite(ratio)) ratios.push_back(ratio);
    }
    auto median = [](std::vector<float> &v) {
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        return v[v.size() / 2];
    };
    if((int)ratios.size() >= ORB_SLAM2::ALIGN_SCALE_MIN_PAIRS)
    {
        const float m = median(ratios);
        int agree = 0;
        for(float r : ratios)
            if(r * ORB_SLAM2::ALIGN_SCALE_BAND >= m && r <= m * ORB_SLAM2::ALIGN_SCALE_BAND) ++agree;
        if(agree >= ORB_SLAM2::ALIGN_SCALE_MIN_AGREE * ratios.size() && m > 0.f && std::isfinite(m))
        {
            scale = m;
            return true;
        }
    }
    // 仅使用同一内点集的配对深度比值估计尺度。
    return false;
}

// 同步过滤：同时过滤索引映射，保持与out3d/out2d一致
static void FilterPnPInputsSync(const std::vector<mcv::Point3f> &in3d,
                                const std::vector<mcv::Point2f> &in2d,
                                const std::vector<int> &inQIdx,
                                const std::vector<int> &inRefIdx,
                                std::vector<mcv::Point3f> &out3d,
                                std::vector<mcv::Point2f> &out2d,
                                std::vector<int> &outQIdx,
                                std::vector<int> &outRefIdx)
{
    out3d.clear(); out2d.clear(); outQIdx.clear(); outRefIdx.clear();
    if(in3d.size()!=in2d.size() || in3d.size()!=inQIdx.size() || in3d.size()!=inRefIdx.size()) return;
    out3d.reserve(in3d.size()); out2d.reserve(in2d.size()); outQIdx.reserve(inQIdx.size()); outRefIdx.reserve(inRefIdx.size());
    auto finite = [](float v){ return std::isfinite(v); };
    for(size_t i=0;i<in3d.size();++i){
        const mcv::Point3f &P = in3d[i]; const mcv::Point2f &q = in2d[i];
        if(!finite(P.x)||!finite(P.y)||!finite(P.z)||!finite(q.x)||!finite(q.y)) continue;
        if(std::fabs(P.x)>ORB_SLAM2::PNP_LIMIT_3D||std::fabs(P.y)>ORB_SLAM2::PNP_LIMIT_3D||std::fabs(P.z)>ORB_SLAM2::PNP_LIMIT_3D) continue;
        if(std::fabs(q.x)>ORB_SLAM2::PNP_LIMIT_2D||std::fabs(q.y)>ORB_SLAM2::PNP_LIMIT_2D) continue;
        out3d.push_back(P); out2d.push_back(q); outQIdx.push_back(inQIdx[i]); outRefIdx.push_back(inRefIdx[i]);
    }
}

// 统一的安全 PnP：不少于 6 个对应点时走 EPnP + RANSAC，输出世界到相机的旋转与平移（double）
static bool SolvePnPSafe(const std::vector<mcv::Point3f>& pts3d,
                         const std::vector<mcv::Point2f>& pts2d,
                         const mcv::Mat& K32,
                         mcv::Mat& Rcw, mcv::Mat& tcw,
                         std::vector<int>& inliers)
{
    // 点数校验：RANSAC 路径要求至少 6 点
    if (pts3d.size() < ORB_SLAM2::PNP_MIN_SAMPLES_RANSAC || pts2d.size() < ORB_SLAM2::PNP_MIN_SAMPLES_RANSAC || pts3d.size() != pts2d.size())
    {
        LOGE("安全PnP求解: 点数不足或数量不匹配 3D=%d 2D=%d", (int)pts3d.size(), (int)pts2d.size());
        return false;
    }

    // 检查输入数据的有效性
    for(size_t i=0; i<pts3d.size(); ++i) {
        if(!std::isfinite(pts3d[i].x) || !std::isfinite(pts3d[i].y) || !std::isfinite(pts3d[i].z) ||
           !std::isfinite(pts2d[i].x) || !std::isfinite(pts2d[i].y)) {
            LOGE("安全PnP求解: 输入数据包含无效值");
            return false;
        }
    }

    try{
        ORB_SLAM2::PnPsolver solver(K32.at<float>(0,0), K32.at<float>(1,1), K32.at<float>(0,2), K32.at<float>(1,2));
        double R[3][3], t[3];
        const bool ok = solver.SolveEpnpRansac(pts3d, pts2d, ORB_SLAM2::PNP_RANSAC_ERROR, ORB_SLAM2::PNP_RANSAC_ITERATIONS,
                                               ORB_SLAM2::PNP_RANSAC_CONFIDENCE, R, t, inliers);
        if(!ok) {
            inliers.clear();
            return false;
        }
        Rcw = mcv::Mat(3,3,MCV_64F);
        tcw = mcv::Mat(3,1,MCV_64F);
        for(int i=0; i<3; ++i) {
            tcw.at<double>(i) = t[i];
            for(int j=0; j<3; ++j)
                Rcw.at<double>(i,j) = R[i][j];
        }
        return true;
    } catch(const std::exception& e){
        LOGE("安全PnP求解: 异常: %s", e.what());
        inliers.clear();
        return false;
    } catch(...){
        LOGE("安全PnP求解: 未知异常");
        inliers.clear();
        return false;
    }
}

// 不同地图没有共同的世界坐标系。每个候选独立求解，内点索引映回过滤后的原数组。
// 单图路径不复制对应点；多图时仅比较通过几何校验的内点数。
template<class Snapshots>
static bool SolveMapPnP(const std::vector<mcv::Point3f>& xyz, const std::vector<mcv::Point2f>& uv,
                        const std::vector<int>& refs, const Snapshots& snaps, const mcv::Mat& K,
                        mcv::Mat& R, mcv::Mat& t, std::vector<int>& inliers, int& mapId)
{
    using namespace ORB_SLAM2;
    if (refs.size() < RELOC_MIN_INLIERS_FOR_ALIGN || refs.size()!=xyz.size() || refs.size()!=uv.size())
        return false;
    const int first = snaps[refs.front()].mapId;
    if (std::all_of(refs.begin(),refs.end(),[&](int i){ return snaps[i].mapId == first; })) {
        mapId = first;
        return SolvePnPSafe(xyz,uv,K,R,t,inliers) && inliers.size() >= RELOC_MIN_INLIERS_FOR_ALIGN;
    }
    std::map<int,std::vector<int>> groups;
    for (size_t i=0; i<refs.size(); ++i) groups[snaps[refs[i]].mapId].push_back(int(i));
    std::vector<decltype(groups)::const_iterator> order;
    order.reserve(groups.size());
    for (auto it = groups.cbegin(); it != groups.cend(); ++it)
        order.push_back(it);
    std::stable_sort(order.begin(), order.end(), [](decltype(groups)::const_iterator a,
                                                     decltype(groups)::const_iterator b) {
        return a->second.size() > b->second.size();
    });
    size_t best = 0, second = 0;
    for (const auto it : order) {
        const auto& group = *it;
        const auto& indices = group.second;
        if (indices.size() < PNP_MIN_SAMPLES_RANSAC) break;
        // 对应点总数是内点数的上界。未解地图若无法改变胜者或歧义判定，后续更小的地图也不用求解。
        if (best >= RELOC_MIN_INLIERS_FOR_ALIGN &&
            best > indices.size() * RELOC_MAP_VOTE_MARGIN &&
            best > second * RELOC_MAP_VOTE_MARGIN) break;
        if (best < RELOC_MIN_INLIERS_FOR_ALIGN && indices.size() < RELOC_MIN_INLIERS_FOR_ALIGN)
            return false;
        std::vector<mcv::Point3f> points;
        std::vector<mcv::Point2f> pixels;
        points.reserve(indices.size());
        pixels.reserve(indices.size());
        for (int i : indices) {
            points.push_back(xyz[i]);
            pixels.push_back(uv[i]);
        }
        std::vector<int> local;
        mcv::Mat rotation, translation;
        if (!SolvePnPSafe(points,pixels,K,rotation,translation,local)) continue;
        if (local.size() <= best) {
            second = std::max(second,local.size());
            continue;
        }
        second = best;
        best = local.size();
        mapId = group.first;
        R = rotation;
        t = translation;
        inliers.clear();
        for (int i : local) inliers.push_back(indices[i]);
    }
    return best >= RELOC_MIN_INLIERS_FOR_ALIGN && best > second * RELOC_MAP_VOTE_MARGIN;
}

// 使用参考快照在主线程快速绑定已加载地图点
void ORB_SLAM2::Tracking::BindLoadedMapPointsUsingSnapshots()
{
    if (mCurrentFrame.N <= 0 || mCurrentFrame.mTcw.empty() ||
        mnMatchesInliers > MAIN_THREAD_BIND_INLIER_THRESHOLD) return;
    mcv::Mat TcwEffective;
    std::shared_ptr<const std::vector<RefMPSnapshot>> refSnaps;
    std::shared_ptr<const std::vector<MapPoint*>> refMPs;
    mcv::Mat refDesc;
    bool haveAlign = false;
    mcv::Mat T_slam_map;
    float alignScale = 1.0f;
    std::vector<int> gridCandidates;
    bool useGrid = false;
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        // 仅在成功对齐后绑定参考地图点；未对齐时返回，跟踪流程继续扫描新点
        if(!mbHaveMapAlign) {
            return;
        }
        refSnaps = mpRefSnapshots;
        refMPs  = mpRefIdxToMP;
        refDesc = mRefDesc;
        haveAlign = mbHaveMapAlign;
        if(!mT_slam_from_map.empty())
            T_slam_map = mT_slam_from_map.clone();
        alignScale = mAlignScale;

        // 在锁内一并完成网格候选点提取
        TcwEffective = !T_slam_map.empty() ? ComposeAligned(mCurrentFrame.mTcw, T_slam_map, alignScale) : mCurrentFrame.mTcw;
        if(mRefGrid.nCols > 0) {
            mcv::Mat RwcM = TcwEffective.rowRange(0,3).colRange(0,3).t();
            mcv::Mat twcM = -RwcM * TcwEffective.rowRange(0,3).col(3);
            mcv::Point3f Ow(twcM.at<float>(0), twcM.at<float>(1), twcM.at<float>(2));
            mRefGrid.GetCandidatesInBBox(Ow, TRACKING_GRID_SEARCH_RADIUS, gridCandidates);
            useGrid = true;
        }
    }
    if (refDesc.empty())
        return;

    if(!refSnaps || !refMPs || refSnaps->empty() || refMPs->empty()) return;
    if(refSnaps->size() != refMPs->size() || refDesc.rows != (int)refMPs->size()) return;

    // 通过当前帧位姿投影快照点，进行半径内最近邻像素匹配（不读 MP 成员）
    const float &fx = mCurrentFrame.fx;
    const float &fy = mCurrentFrame.fy;
    const float &cx = mCurrentFrame.cx;
    const float &cy = mCurrentFrame.cy;

    mcv::Mat RcwM = TcwEffective.rowRange(0,3).colRange(0,3);
    mcv::Mat tcwM = TcwEffective.rowRange(0,3).col(3);
    float Rcw[9] = {
        RcwM.at<float>(0,0), RcwM.at<float>(0,1), RcwM.at<float>(0,2),
        RcwM.at<float>(1,0), RcwM.at<float>(1,1), RcwM.at<float>(1,2),
        RcwM.at<float>(2,0), RcwM.at<float>(2,1), RcwM.at<float>(2,2)
    };
    float tcw[3] = { tcwM.at<float>(0), tcwM.at<float>(1), tcwM.at<float>(2) };

    const int curMapId = mnCurrentMapId.load();

    const int nMaxBind = std::min(MAIN_THREAD_MAX_BIND_PER_FRAME, (int)refSnaps->size());
    int projBinds = 0;

    // 投影所有可见点，根据质量排序后绑定
    struct BindCandidate { int refIdx; int frameIdx; float projErr; float depth; };
    std::vector<BindCandidate> candidates; candidates.reserve(nMaxBind * 2);

    const float radius = haveAlign ? TRACKING_SEARCH_RADIUS_ALIGNED : TRACKING_SEARCH_RADIUS_UNALIGNED;

    const size_t totalPoints = useGrid ? gridCandidates.size() : refSnaps->size();

    // 进一步限制处理数量
    int stride = 1;
    if(totalPoints > TRACKING_CANDIDATE_STRIDE_THRESHOLD) stride = (int)(totalPoints / TRACKING_CANDIDATE_STRIDE_THRESHOLD) + 1;

    // 遍历所有参考点，找到可投影的候选
    for(size_t k=0; k < totalPoints; k += stride){
        size_t i = useGrid ? gridCandidates[k] : k;
        if(i >= refSnaps->size()) continue;

        const RefMPSnapshot &s = (*refSnaps)[i];

        // 只投影当前激活地图的点
        if(s.mapId != curMapId && curMapId != -1) continue;

        float u=0.f,v=0.f,Z=0.f;
        ProjectPwWithRTK(Rcw, tcw, s.Pw, fx, fy, cx, cy, u, v, Z);
        if(Z<=0 || Z>BIND_MAX_DEPTH) continue; // 过滤深度异常的点
        if(u<0 || u>=mCurrentFrame.mnMaxX || v<0 || v>=mCurrentFrame.mnMaxY) continue;

        static thread_local std::vector<size_t> s_bindIndices;
        s_bindIndices.clear();
        mCurrentFrame.GetFeaturesInArea(u, v, radius, s_bindIndices);

        const vector<size_t>& vIndices = s_bindIndices;
        if (vIndices.empty())
            continue;
        int bestIdx = -1;
        float bestDist = 1e10f;
        for (size_t j : vIndices)
        {
            if (mCurrentFrame.mvpMapPoints[j])
                continue; // 已经有绑定
            const mcv::Point2f &pt = mCurrentFrame.mvKeysUn[j].pt;
            float du = pt.x - u;
            float dv = pt.y - v;
            float r2 = du * du + dv * dv;
            if (r2 > radius * radius)
                continue;
            if (r2 < bestDist)
            {
                bestDist = r2;
                bestIdx = (int)j;
            }
        }

        if(bestIdx>=0 && bestDist<1e9f){
            // 计算投影质量得分：距离越小、深度越合理，得分越高
            candidates.push_back({(int)i, bestIdx, bestDist, Z});
        }
    }

    // 先按投影误差排序去重，再消耗绑定预算。
    std::sort(candidates.begin(), candidates.end(), [](const BindCandidate& a, const BindCandidate& b) {
        return a.projErr != b.projErr ? a.projErr < b.projErr : a.refIdx < b.refIdx;
    });

    // 绑定候选（已按误差保证前 nMaxBind 为最优；去重确保一个特征点只绑定一次）
    std::vector<bool> frameUsed(mCurrentFrame.N, false);
    for(const auto &c : candidates){
        if(projBinds >= nMaxBind) break;
        if(frameUsed[c.frameIdx]) continue; // 该特征点已被绑定

        MapPoint* pMP = (*refMPs)[c.refIdx];
        if(pMP && !pMP->isBad()){
            mCurrentFrame.mvpMapPoints[c.frameIdx] = pMP;
            frameUsed[c.frameIdx] = true;
            projBinds++;
        }
    }
}
void ORB_SLAM2::Tracking::BuildLoadedRefCache()
{
    // 构建保护：重入时直接返回，保证描述符与索引同步
    bool expected=false; if(!mRefBuilding.compare_exchange_strong(expected, true)) return;

    // 节流：增量驱动
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        if(mRefDesc.rows > 0 && mpRefIdxToMP && !mpRefIdxToMP->empty() && !mRefHasLoaded && !mpMap->GetLoadedMapMPCount())
        {
            const long long curMP = mpMap->MapPointsInMap();
            const long long curKF = mpMap->KeyFramesInMap();
            const long long mpBudget = mRefLastBuildMPCount + std::max<long long>(50, mRefLastBuildMPCount / 20);
            if(curMP <= mpBudget && curKF <= mRefLastBuildKFCount + 3)
            {
                lk.unlock();
                mRefBuilding.store(false);
                return;
            }
        }
    }

    // 使用双缓冲在锁外构建
    std::vector<MapPoint*> newRefIdxToMP;
    std::vector<RefMPSnapshot> newRefSnapshots;
    std::vector<size_t> objects;
    std::vector<uint8_t> descBuf; // 行主序描述子缓冲（每行 ORB_DESC_COLS 字节）

    const vector<MapPoint*> allMPs = mpMap->GetAllMapPoints();

    // 扫描分两步：第一遍只做指针级筛选确定 hasLoaded 与候选集，第二遍仅对入选点各取一次描述子
    bool hasLoaded = false;
    std::vector<MapPoint*> candidates;
    candidates.reserve(allMPs.size());
    for(MapPoint* p : allMPs) {
        if(!p || p->isBad()) continue;
        if(p->mbFromLoadedMap) hasLoaded = true;
        candidates.push_back(p);
    }
    // 存在加载点时仅缓存加载点，否则缓存当前地图自身的点
    // 该缓存是 KFDB 候选失败后的降级重定位与对齐后投影绑定的数据来源，置空会导致跟踪丢失后难以恢复
    if(hasLoaded) {
        size_t kept = 0;
        for(MapPoint* p : candidates) {
            if(p->mbFromLoadedMap) candidates[kept++] = p;
        }
        candidates.resize(kept);
    }

    const size_t limit = std::min<size_t>(candidates.size(), (size_t)TRACKING_REF_CACHE_LIMIT);
    newRefIdxToMP.reserve(limit);
    newRefSnapshots.reserve(limit);
    objects.reserve(limit);
    descBuf.reserve(limit * ORB_DESC_COLS);

    int rowIdx = 0;
    int loopCnt = 0;
    const size_t nCand = candidates.size();
    for(size_t ci = 0; ci < nCand; ++ci) {
        // 定期检查退出标记
        if(++loopCnt % 100 == 0 && mbRelocThreadStop) break;

        MapPoint* p = candidates[ci];
        if(rowIdx >= (int)limit) break;

        // 每点仅取一次描述子（GetDescriptor 为原子 shared_ptr 读 + 32B 拷贝）
        uint8_t dbuf[ORB_DESC_COLS];
        if(!p->GetDescriptor(dbuf)) continue;

        descBuf.insert(descBuf.end(), dbuf, dbuf + ORB_DESC_COLS);
        newRefIdxToMP.push_back(p);

        // 复制必要的几何信息到快照
        RefMPSnapshot snap;
        {
            mcv::Point3f Pw;
            p->GetWorldPos(Pw);
            snap.Pw = Pw;
        }
        snap.minD = p->GetMinDistanceInvariance();
        snap.maxD = p->GetMaxDistanceInvariance();
        snap.mapId = p->GetMapId();
        newRefSnapshots.push_back(snap);

        // HBST的叶节点映射（行索引）
        objects.push_back(rowIdx);
        rowIdx++;
    }

    // 由缓冲一次性构造描述子矩阵（行数已知，整体 memcpy 一次）
    mcv::Mat newRefDesc;
    if(rowIdx > 0) {
        newRefDesc = mcv::Mat(rowIdx, ORB_DESC_COLS, MCV_8U);
        memcpy(newRefDesc.data, descBuf.data(), (size_t)rowIdx * ORB_DESC_COLS);
    }

    // 构建 HBST 树
    std::shared_ptr<HBSTTree> pNewRefTree = std::make_shared<HBSTTree>();
    if (!newRefDesc.empty() && !objects.empty()) {
        HBSTTree::MatchableVector matchables = HBSTTree::getMatchables(newRefDesc, objects, 0);
        pNewRefTree->add(matchables);
    }

    // 构建空间网格索引
    LoadedMapGrid newGrid;
    newGrid.Build(newRefSnapshots, LOADED_MAP_GRID_CELL_SIZE);

    // 发布不可变快照
    auto pNewSnaps = std::make_shared<const std::vector<RefMPSnapshot>>(std::move(newRefSnapshots));
    auto pNewIdxToMP = std::make_shared<const std::vector<MapPoint*>>(std::move(newRefIdxToMP));
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        mRefDesc = newRefDesc; // 浅拷贝（引用计数）
        mpRefIdxToMP = pNewIdxToMP;
        mpRefSnapshots = pNewSnaps;
        mpRefTree = pNewRefTree;
        mRefHasLoaded = hasLoaded;
        mRefCachedMPCount = (int)mpRefIdxToMP->size();
        mRefLastBuildTs = mLastTimestamp;
        mRefLastBuildMPCount = (long long)allMPs.size();
        mRefLastBuildKFCount = mpMap->KeyFramesInMap();
        mRefGrid = std::move(newGrid); // 一并原子更新网格
    }

    // 后台重定位在本轮继续匹配当前快照，快照序号保持不变。
    mRefBuilding.store(false);
}

void ORB_SLAM2::Tracking::InvalidateRefCache()
{
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        mRefCacheDirty.store(true);
    }
    // 唤醒后台重定位线程（其等待谓词包含 mRefCacheDirty）
    mCvReloc.notify_all();
}

void ORB_SLAM2::Tracking::PublishRelocAlignment(const mcv::Mat &TslamFromMap, float scale, int inliers, float conf, double ts, int mapId)
{
    std::unique_lock<std::mutex> lk(mMutexRelocBuf);
    mRelocSeqProduced++;
    mRelocBuf.seq = mRelocSeqProduced;
    mRelocBuf.T_slam_from_map = TslamFromMap.clone();
    mRelocBuf.scale = scale;
    mRelocBuf.inliers = inliers;
    mRelocBuf.confidence = conf;
    mRelocBuf.ts = ts;
    mRelocBuf.mapId = mapId;
}

bool ORB_SLAM2::Tracking::TryConsumeRelocAlignment(RelocAlignResult &out)
{
    std::unique_lock<std::mutex> lk(mMutexRelocBuf);
    if(mRelocSeqProduced == mRelocSeqConsumed) return false;
    mRelocSeqConsumed = mRelocSeqProduced;
    out = mRelocBuf;
    return true;
}

// 平滑对齐更新：使用EMA（指数移动平均）减少单帧抖动
void ORB_SLAM2::Tracking::SmoothAlignmentLocked(const mcv::Mat &T_new, float scale, int inliers, float confidence)
{
    // 质量检查：只接受高质量的对齐结果
    const int minInliersForUpdate = TRACKING_ALIGN_MIN_INLIERS_UPDATE;
    const float minConfidenceForUpdate = TRACKING_ALIGN_MIN_CONFIDENCE_UPDATE;

    if(inliers < minInliersForUpdate || confidence < minConfidenceForUpdate) {
        return; // 质量不足，不更新
    }
    // alpha 根据质量动态调整：质量越高，新值权重越大
    float qualityScore = std::min(ALIGN_QUALITY_SCORE_CAP, static_cast<float>(inliers));
    float alpha = std::min(ALIGN_EMA_MAX_ALPHA, confidence * qualityScore / ALIGN_QUALITY_SCORE_CAP);
    alpha = std::max(ALIGN_EMA_MIN_ALPHA, alpha);

    // 直接在原矩阵上更新
    mcv::Mat& smoothed = mSmoothedT_slam_from_map;

    // smoothed = (1-alpha)*smoothed + alpha*T_new
    // 仅更新旋转与平移部分（前 3 行 4 列）
    float oneMinusAlpha = 1.0f - alpha;
    for(int i = 0; i < 3; i++) {
        float* smoothRow = smoothed.ptr<float>(i);
        const float* newRow = T_new.ptr<float>(i);
        for(int j = 0; j < 4; j++) {
            smoothRow[j] = oneMinusAlpha * smoothRow[j] + alpha * newRow[j];
        }
    }

    // 旋转矩阵正交化（保证旋转矩阵的有效性）
    {
        const float* rn0 = T_new.ptr<float>(0);
        const float* rn1 = T_new.ptr<float>(1);
        const float* rn2 = T_new.ptr<float>(2);
        float* r0 = smoothed.ptr<float>(0);
        float* r1 = smoothed.ptr<float>(1);
        float* r2 = smoothed.ptr<float>(2);

        // 行 0 归一化；零向量则放弃本次平滑的旋转，直接采用 T_new 的旋转
        float n0 = sqrtf(r0[0]*r0[0] + r0[1]*r0[1] + r0[2]*r0[2]);
        if(n0 > 1e-12f) {
            float inv = 1.0f/n0; r0[0]*=inv; r0[1]*=inv; r0[2]*=inv;
        } else {
            r0[0]=rn0[0]; r0[1]=rn0[1]; r0[2]=rn0[2];
            r1[0]=rn1[0]; r1[1]=rn1[1]; r1[2]=rn1[2];
            r2[0]=rn2[0]; r2[1]=rn2[1]; r2[2]=rn2[2];
        }

        // 行 1 去除行 0 分量后归一化；(反)平行时以叉积重建
        float d = r1[0]*r0[0] + r1[1]*r0[1] + r1[2]*r0[2];
        r1[0]-=d*r0[0]; r1[1]-=d*r0[1]; r1[2]-=d*r0[2];
        float n1 = sqrtf(r1[0]*r1[0] + r1[1]*r1[1] + r1[2]*r1[2]);
        if(n1 <= 1e-12f && n0 > 1e-12f)
        {
            // 取 r0 绝对值最小的分量对应的坐标轴 e：|r0*e| >= sqrt(2/3)，必非退化
            float e[3] = {0.f, 0.f, 0.f};
            const float a0 = fabsf(r0[0]), a1 = fabsf(r0[1]), a2 = fabsf(r0[2]);
            if(a0 <= a1 && a0 <= a2)      e[0] = 1.f;
            else if(a1 <= a2)             e[1] = 1.f;
            else                          e[2] = 1.f;
            r1[0] = r0[1]*e[2] - r0[2]*e[1];
            r1[1] = r0[2]*e[0] - r0[0]*e[2];
            r1[2] = r0[0]*e[1] - r0[1]*e[0];
            n1 = sqrtf(r1[0]*r1[0] + r1[1]*r1[1] + r1[2]*r1[2]);
        }
        if(n1 > 1e-12f) { float inv = 1.0f/n1; r1[0]*=inv; r1[1]*=inv; r1[2]*=inv; }

        // 行 2 = 行 0 * 行 1（右手系）
        r2[0] = r0[1]*r1[2] - r0[2]*r1[1];
        r2[1] = r0[2]*r1[0] - r0[0]*r1[2];
        r2[2] = r0[0]*r1[1] - r0[1]*r1[0];
    }

    // 尺度在对数域做同样的指数平滑
    mAlignScale = std::exp((1.0f - alpha) * std::log(mAlignScale) + alpha * std::log(scale));

    // 更新主对齐变换
    mT_slam_from_map = mSmoothedT_slam_from_map;

    mAlignUpdateCount++;
}

using namespace std;

namespace ORB_SLAM2
{

Tracking::Tracking(System *pSys, FrameDrawer *pFrameDrawer,  Map *pMap, KeyFrameDatabase* pKFDB, const string &strSettingPath, const int sensor):
    mState(NO_IMAGES_YET), mSensor(sensor), mbOnlyTracking(false), mbVO(false),
    mpKeyFrameDB(pKFDB), mpInitializer(nullptr), mLastInitAttemptTime(0.0), mpSystem(pSys),
    mpFrameDrawer(pFrameDrawer),  mpMap(pMap), mnLastRelocFrameId(0), mnCurrentMapId(0),
    mCfgTopKWords(SYSTEM_RELOC_CONFIG_TOP_K), mCfgMaxCandidates(SYSTEM_RELOC_CONFIG_MAX_CANDIDATES), mCfgMatchChunk(SYSTEM_RELOC_CONFIG_MATCH_CHUNK),
    mCfgMaxBindInliers(SYSTEM_RELOC_CONFIG_MAX_BIND_INLIERS), mCfgMaxProjBinds(SYSTEM_RELOC_CONFIG_MAX_PROJ_BINDS), mConsecutiveLostFrames(0)
{
    // 相机参数
    float fx = CAMERA_FX;
    float fy = CAMERA_FY;
    float cx = CAMERA_CX;
    float cy = CAMERA_CY;

    mcv::Mat K = mcv::Mat::eye(3,3,MCV_32F);
    K.at<float>(0,0) = fx;
    K.at<float>(1,1) = fy;
    K.at<float>(0,2) = cx;
    K.at<float>(1,2) = cy;
    K.copyTo(mK);

    mcv::Mat DistCoef(4,1,MCV_32F);
    DistCoef.at<float>(0) = CAMERA_K1;
    DistCoef.at<float>(1) = CAMERA_K2;
    DistCoef.at<float>(2) = CAMERA_P1;
    DistCoef.at<float>(3) = CAMERA_P2;
    const float k3 = CAMERA_K3;
    if(k3!=0)
    {
        DistCoef.resize(5);
        DistCoef.at<float>(4) = k3;
    }
    DistCoef.copyTo(mDistCoef);

    mbf = 0; // bf 参数在单目相机中不使用

    float fps = CAMERA_FPS;
    if(fps==0)
        fps=SYSTEM_FPS;

    // 插入关键帧和检查重定位的最大/最小帧数
    mMinFrames = (mSensor==System::MONOCULAR) ? TRACKING_MIN_FRAMES_MONO : 0;
    mMaxFrames = fps;

    int nRGB = CAMERA_RGB;
    mbRGB = nRGB;

    int nFeatures = ORB_EXTRACTOR_N_FEATURES;
    float fScaleFactor = ORB_EXTRACTOR_SCALE_FACTOR;
    int nLevels = ORB_EXTRACTOR_N_LEVELS;
    int fIniThFAST = ORB_EXTRACTOR_INI_TH_FAST;
    int fMinThFAST = ORB_EXTRACTOR_MIN_TH_FAST;

    mpORBextractorLeft.reset(new ORBextractor(nFeatures,fScaleFactor,nLevels,fIniThFAST,fMinThFAST));

    // 仅支持单目模式
    mpIniORBextractor.reset(new ORBextractor(INITIALIZER_FEATURE_MULTIPLIER*nFeatures,fScaleFactor,nLevels,fIniThFAST,fMinThFAST));

    // 设置重定位配置（topKWords/maxCandidates/matchChunk/bgSleepUs/maxBindInliers/maxProjBinds）
    SetRelocConfig(SYSTEM_RELOC_CONFIG_TOP_K, SYSTEM_RELOC_CONFIG_MAX_CANDIDATES, SYSTEM_RELOC_CONFIG_MATCH_CHUNK, SYSTEM_RELOC_CONFIG_BG_SLEEP_US, SYSTEM_RELOC_CONFIG_MAX_BIND_INLIERS, SYSTEM_RELOC_CONFIG_MAX_PROJ_BINDS);
}

void Tracking::GlobalRelocLoop(int sessionId)
{
    SetCurrentThreadNice(SLAM_NICE_WORKER);
    // 定期尝试使用2D-3D匹配+PnP将SLAM与加载的地图对齐
    mLastBgRunTime = std::chrono::steady_clock::now();

    while(true){
        mcv::Mat desc;
        std::vector<mcv::KeyPoint> keys;
        int N = 0;
        double ts = 0.0;
        mcv::Mat TcwSlam, K;
        std::vector<float> slamDepth;

        mcv::Mat refDesc;
        std::shared_ptr<const std::vector<RefMPSnapshot>> refSnaps;
        std::shared_ptr<HBSTTree> pTree;

        // 本轮处理期间置忙，任一出口（continue/break/末尾）都在析构时清除
        struct RelocBusyGuard {
            std::atomic<bool>& busy;
            ~RelocBusyGuard() { busy.store(false, std::memory_order_release); }
        } relocBusyGuard{mbRelocBusy};

        // 1. 确定性事件等待：有新帧快照、缓存失效请求或停止信号时被唤醒
        {
            std::unique_lock<std::mutex> lk(mMutexReloc);
            mCvReloc.wait(lk, [this, sessionId]{
                return mbRelocThreadStop ||
                       mRelocThreadSessionId.load() != sessionId ||
                       mSnapSeqProduced != mSnapSeqConsumed ||
                       mRefCacheDirty.load();
            });

            if(mbRelocThreadStop || mRelocThreadSessionId.load() != sessionId)
                break;

            // 标记已消费最新快照；与消费在同一临界区内置忙，空闲查询不会落在两者之间
            mSnapSeqConsumed.store(mSnapSeqProduced.load());
            mbRelocBusy.store(true, std::memory_order_release);

            // 状态检查：系统未初始化或地图无点时跳过，等待下一次快照事件
            if(mState == NO_IMAGES_YET || mState == NOT_INITIALIZED || mpMap->MapPointsInMap() == 0) {
                // 地图无点时也消费缓存失效请求
                mRefCacheDirty.store(false);
                continue;
            }

            // 提取当前帧快照
            // 描述子浅拷贝，数据缓冲不可变
            if(!mLastDesc.empty()) desc = mLastDesc;
            keys = mLastKeysUn;
            N = mLastN;
            ts = mLastTimestamp;
            TcwSlam = mLastTcwSlam; // 发布后只读，引用计数保持缓冲有效
            slamDepth = mLastSlamDepth;
            K = mLastCalibration;

            // 若缓存被主线程标记失效（跟踪丢失/加载地图/重置），或尚未构建，在后台线程构建。
            if(mRefCacheDirty.exchange(false) || mRefDesc.empty() ||
               !mpRefSnapshots || mRefDesc.rows != (int)mpRefSnapshots->size()) {
                lk.unlock();
                BuildLoadedRefCache();
                lk.lock();
            }

            if(mbRelocThreadStop || mRelocThreadSessionId.load() != sessionId)
                break;

            // 取不可变快照；未加载地图点或缓存为空时跳过匹配与 PnP
            if(mRefHasLoaded && !mRefDesc.empty() && mpRefSnapshots && !mpRefSnapshots->empty() && mpRefTree) {
                refDesc = mRefDesc;
                refSnaps = mpRefSnapshots;
                pTree = mpRefTree;
            }
        }

        // 数据合法性校验
        if(desc.empty() || N <= 0 || TcwSlam.empty() || refDesc.empty() || refDesc.cols != desc.cols || !pTree) {
            continue;
        }

        std::vector<mcv::Point2f> pts2d;
        std::vector<mcv::Point3f> pts3d;
        std::vector<int> qIdx;
        std::vector<int> refIdx;
        std::vector<int> descDist;
        int keptPairs = 0;

        if (pTree && !desc.empty() && refDesc.rows > 0 && refSnaps && refDesc.rows == (int)refSnaps->size()) {
            const int rows = std::min(N, desc.rows);
            pts2d.reserve(rows);
            pts3d.reserve(rows);
            qIdx.reserve(rows);
            refIdx.reserve(rows);
            descDist.reserve(rows);
            for (int idx2D = 0; idx2D < rows; ++idx2D) {
                const HBSTMatchable query(idx2D, desc.row(idx2D));
                uint32_t distance = HBST_MATCH_MAX_DIST;
                const auto* best = pTree->matchBest(query, distance);
                if (!best || best->singleObject() >= refSnaps->size()) continue;
                const int rRef = best->singleObject();
                const RefMPSnapshot& s = (*refSnaps)[rRef];
                pts2d.push_back(keys[idx2D].pt);
                pts3d.emplace_back(s.Pw.x, s.Pw.y, s.Pw.z);
                qIdx.push_back(idx2D);
                refIdx.push_back(rRef);
                descDist.push_back(distance);
                ++keptPairs;
            }
        }

        // 实时匹配分数：归一化匹配覆盖率，供 UI 展示重定位置信度
        float matchScore = 0.0f;
        if(N>0){
            matchScore = std::min(1.0f, (float)keptPairs / std::max(RELO_MATCH_SCORE_DIVISOR, (float)N*0.5f));
        }
        mRelocMatchScore.store(matchScore);

        // 去重与裁剪：对相同参考索引仅保留距离最小者，并限制样本上限以降低RANSAC代价
        if(!refIdx.empty()){
            std::unordered_map<int, size_t> bestPosByRef; bestPosByRef.reserve(refIdx.size());
            for(size_t i=0;i<refIdx.size();++i){
                int r = refIdx[i];
                auto it = bestPosByRef.find(r);
                if(it==bestPosByRef.end()) bestPosByRef[r]=i;
                else{
                    size_t prev = it->second;
                    if(descDist[i] < descDist[prev]) bestPosByRef[r]=i;
                }
            }
            // 组装去重后的索引集合
            std::vector<size_t> keep; keep.reserve(bestPosByRef.size());
            for(auto &kv: bestPosByRef) keep.push_back(kv.second);
            // 按距离升序截断到上限
            const size_t MAX_PNP_SAMPLES = RELO_BG_PNP_MAX_SAMPLES;
            std::nth_element(keep.begin(), keep.begin()+std::min(keep.size(), MAX_PNP_SAMPLES), keep.end(),
                             [&](size_t a, size_t b){ return descDist[a] < descDist[b]; });
            if(keep.size() > MAX_PNP_SAMPLES) keep.resize(MAX_PNP_SAMPLES);
            // 重排到新的容器
            std::vector<mcv::Point2f> n2d; n2d.reserve(keep.size());
            std::vector<mcv::Point3f> n3d; n3d.reserve(keep.size());
            std::vector<int> nq; nq.reserve(keep.size());
            std::vector<int> nr; nr.reserve(keep.size());
            std::sort(keep.begin(), keep.end(), [&](size_t a, size_t b){ return descDist[a] < descDist[b]; });
            for(size_t id : keep){ n2d.push_back(pts2d[id]); n3d.push_back(pts3d[id]); nq.push_back(qIdx[id]); nr.push_back(refIdx[id]); }
            pts2d.swap(n2d); pts3d.swap(n3d); qIdx.swap(nq); refIdx.swap(nr);
        }

        int cooldown = mRelocCooldownFrames.load();
        while (cooldown > 0 && !mRelocCooldownFrames.compare_exchange_weak(cooldown, cooldown - 1)) {}
        if (cooldown > 0 || pts3d.size() < RELOC_MIN_INLIERS_FOR_ALIGN) continue;

        std::vector<mcv::Point3f> f3d;
        std::vector<mcv::Point2f> f2d;
        std::vector<int> fq, fr, inliers;
        FilterPnPInputsSync(pts3d, pts2d, qIdx, refIdx, f3d, f2d, fq, fr);
        int mapId = -1;
        mcv::Mat R, tvec;
        if (!SolveMapPnP(f3d, f2d, fr, *refSnaps, K, R, tvec, inliers, mapId) || mapId == -1) {
            mRelocCooldownFrames = TRACKING_RELOC_COOLDOWN_FRAMES;
            continue;
        }
        float scale = 1.f;
        if (!EstimateAlignScale(R, tvec, f3d, fq, inliers, slamDepth, scale)) {
            std::unique_lock<std::mutex> lk(mMutexReloc);
            if (!mbHaveMapAlign || mnCurrentMapId.load() != mapId || !(mAlignScale > 0.f)) continue;
            scale = mAlignScale;
        }
        mcv::Mat TcwMap = mcv::Mat::eye(4,4,MCV_32F);
        R.copyTo(TcwMap.rowRange(0,3).colRange(0,3));
        tvec.copyTo(TcwMap.rowRange(0,3).col(3));
        mcv::Mat scaled = TcwSlam.clone();
        for (int r=0; r<3; ++r) scaled.at<float>(r,3) *= scale;
        const float confidence = std::min(1.f, inliers.size()/RELOC_CONF_NORM_INLIERS);
        PublishRelocAlignment(scaled.inv()*TcwMap, scale, int(inliers.size()), confidence, ts, mapId);
    }
}

void Tracking::StartGlobalRelocThread()
{
    std::unique_lock<std::mutex> lk(mMutexReloc);
    if(mptGlobalReloc) return;
    mbRelocThreadStop = false;
    mRelocThreadSessionId++; // 递增会话ID，使旧线程安全退出
    mptGlobalReloc = new std::thread(&Tracking::GlobalRelocLoop, this, mRelocThreadSessionId.load());
}

void Tracking::StopGlobalRelocThread()
{
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        if(!mptGlobalReloc) return;
        mbRelocThreadStop = true;
        mRelocThreadSessionId++; // 递增会话ID，强制任何被分离的旧线程立即退出
    }
    if(mptGlobalReloc){
        mCvReloc.notify_all();
        if(mptGlobalReloc->joinable()) {
            mptGlobalReloc->join();
        }
        delete mptGlobalReloc;
        mptGlobalReloc = nullptr;
    }
}

void Tracking::SetRelocConfig(int topKWords, int maxCandidates, int matchChunk, int bgSleepUs,
                        int maxBindInliers, int maxProjBinds)
{
    // 设置重定位参数：topKWords/maxCandidates/matchChunk/bgSleepUs/maxBindInliers/maxProjBinds

    if(topKWords>0) mCfgTopKWords = topKWords;
    if(maxCandidates>0) mCfgMaxCandidates = maxCandidates;
    if(matchChunk>0) mCfgMatchChunk = matchChunk;
    if(maxBindInliers>0) mCfgMaxBindInliers = maxBindInliers;
    if(maxProjBinds>0) mCfgMaxProjBinds = maxProjBinds;

    if(mCfgMaxCandidates > RELOC_MAX_CANDIDATES_HARD_CAP) mCfgMaxCandidates = RELOC_MAX_CANDIDATES_HARD_CAP; // 限制候选数量
}

void Tracking::ClearMapAlignment()
{
    std::unique_lock<std::mutex> lk(mMutexReloc);
    mbHaveMapAlign = false;
    mAlignConfidence = 0.0f;
    mLastAlignTs = 0.0;
    mT_slam_from_map.release();
    mSmoothedT_slam_from_map.release();
    mAlignScale = 1.0f;
    mAlignUpdateCount = 0;

    mPendingMapId = -1;
    mPendingMapCount = 0;
    mNoCurMapLoadedInliersFrames = 0;
    mLastAcceptedAlignInliers = 0;
}

mcv::Mat Tracking::GetMapAlignedPose(const mcv::Mat &TcwSlam, mcv::Mat* localModel)
{
    std::unique_lock<std::mutex> lk(mMutexReloc);
    if(!mbHaveMapAlign || mT_slam_from_map.empty()) return TcwSlam.clone();
    if (localModel) {
        // 本地锚点模型与相机位姿共用对齐快照，模型按 S^-1 M_s 变换。
        mcv::Mat scaled = localModel->clone();
        for (int i=0; i<3; ++i) scaled.at<float>(i,3) *= mAlignScale;
        *localModel = mT_slam_from_map.inv() * scaled;
    }
    return ComposeAligned(TcwSlam, mT_slam_from_map, mAlignScale);
}

bool Tracking::IsRelocIdle() const
{
    std::unique_lock<std::mutex> lk(mMutexReloc);
    return !mbRelocBusy.load(std::memory_order_acquire) &&
           mSnapSeqProduced.load() == mSnapSeqConsumed.load() && !mRefCacheDirty.load();
}

bool Tracking::HasLoadedMapData() const
{
    // 自建点也可以生成回退缓存，不能据此判定已加载地图。
    std::unique_lock<std::mutex> lk(mMutexReloc);
    return mRefHasLoaded && mpRefSnapshots && !mpRefSnapshots->empty();
}

Tracking::~Tracking()
{
    StopGlobalRelocThread();
}

void Tracking::SetLocalMapper(LocalMapping *pLocalMapper)
{
    mpLocalMapper=pLocalMapper;
}

void Tracking::SetLoopClosing(LoopClosing *pLoopClosing)
{
    mpLoopClosing=pLoopClosing;
}

void Tracking::SetMap(Map *pMap)
{
    mpMap = pMap;
}

mcv::Mat Tracking::GrabImageMonocular(const mcv::Mat &im, const double &timestamp)
{
    VT_PROFILE_FUNCTION();

    if(im.channels()==3 || im.channels()==4)
    {
        mImGray.create(im.rows, im.cols, MCV_8UC1);
        mcv::ToGray8u(im.data, im.step, im.cols, im.rows, im.channels(), !mbRGB, mImGray.data, mImGray.step);
    }
    const mcv::Mat& gray = im.channels() == 1 ? im : mImGray;

    {
        VT_PROFILE_SCOPE("Tracking::FrameConstruction");
        if(mState==NOT_INITIALIZED || mState==NO_IMAGES_YET)
            mCurrentFrame = Frame(gray,timestamp,mpIniORBextractor.get(),mK,mDistCoef,mbf);
        else
            mCurrentFrame = Frame(gray,timestamp,mpORBextractorLeft.get(),mK,mDistCoef,mbf);
    }

    Track();

    return mCurrentFrame.mTcw.clone();
}

void Tracking::Track()
{
    VT_PROFILE_FUNCTION();
    if(mState==NO_IMAGES_YET)
    {
        mState = NOT_INITIALIZED;
    }

    mLastProcessedState=mState;
    if (mState == NOT_INITIALIZED)
    {
        VT_PROFILE_SCOPE("Tracking::MonocularInitialization");
        // 仅支持单目初始化
        MonocularInitialization();

        if (mState != OK)
            return;
    }
    else
    {
        // 已初始化：跟踪当前帧
        bool bOK;

        // 使用运动模型或重定位进行初始相机位姿估计（如果跟踪丢失）
        if(!mbOnlyTracking)
        {
            if(mState==OK)
            {
                // GetReplaced 以 acquire 读取；失效点保留到地图清理，不因 BA 占锁跳过。
                CheckReplacedInLastFrame();

                VT_PROFILE_SCOPE("Tracking::TrackWithMotionModel");
                bOK = TrackWithMotionModel();
                if(!bOK)
                {
                    VT_PROFILE_SCOPE("Tracking::TrackRefKF_Fallback");
                    bOK = TrackReferenceKeyFrame();
                }
            }
            else
            {
                VT_PROFILE_SCOPE("Tracking::Relocalization");
                bOK = Relocalization();
            }
        }
        else
        {
            // 定位模式：局部建图已停用
            if(mState==LOST)
            {
                bOK = Relocalization();
            }
            else
            {
                if(!mbVO)
                {
                    // 上一帧在地图中跟踪到足够的地图点
                    bOK = TrackWithMotionModel();
                    if(!bOK)
                    {
                        bOK = TrackReferenceKeyFrame();
                    }
                }
                else
                {
                    bool bOKMM = false;
                    bool bOKReloc = false;
                    vector<MapPoint*> vpMPsMM;
                    vector<bool> vbOutMM;
                    mcv::Mat TcwMM;
                    bOKMM = TrackWithMotionModel();
                    if(bOKMM)
                    {
                        vpMPsMM = mCurrentFrame.mvpMapPoints;
                        vbOutMM = mCurrentFrame.mvbOutlier;
                        TcwMM = mCurrentFrame.mTcw.clone();
                    }
                    // VO 模式下尝试重定位以跳出退化（隔帧执行）
                    if(mCurrentFrame.mnId % 2 == 0)
                        bOKReloc = Relocalization();
                    else
                        bOKReloc = false;

                    if(bOKMM && !bOKReloc)
                    {
                        mCurrentFrame.SetPose(TcwMM);
                        mCurrentFrame.mvpMapPoints = vpMPsMM;
                        mCurrentFrame.mvbOutlier = vbOutMM;

                        if(mbVO)
                        {
                            for(int i =0; i<mCurrentFrame.N; i++)
                            {
                                if(mCurrentFrame.mvpMapPoints[i] && !mCurrentFrame.mvbOutlier[i])
                                {
                                    mCurrentFrame.mvpMapPoints[i]->IncreaseFound();
                                }
                            }
                        }
                    }
                    else if(bOKReloc)
                    {
                        mbVO = false;
                    }

                    bOK = bOKReloc || bOKMM;
                }
            }
        }

        mCurrentFrame.mpReferenceKF = mpReferenceKF;

        // 已有相机位姿与初始匹配估计时，执行局部地图跟踪
        if(!mbOnlyTracking)
        {
            if(bOK)
            {
                VT_PROFILE_SCOPE("Tracking::TrackLocalMap");
                bOK = TrackLocalMap();
            }
        }
        else
        {
            // mbVO 为 true 时地图点匹配稀少，跳过 TrackLocalMap；重定位成功后恢复
            if(bOK && !mbVO)
            {
                VT_PROFILE_SCOPE("Tracking::TrackLocalMap_VO");
                bOK = TrackLocalMap();
            }
        }

        if(bOK) {
            mState = OK;
        }
        else {
            if(mState == OK) {
                InvalidateRefCache(); // 异步失效引用缓存
            }
            mState=LOST;
            // 进入丢失态，中止局部 BA 以让出算力，下一关键帧会重新发起
            if(mpLocalMapper)
                mpLocalMapper->InterruptBA();
        }

        // 更新绘制器

        // 如果跟踪良好，检查是否插入关键帧
        if(bOK)
        {
            // 更新运动模型（重定位帧刚找回位姿，不存在连续帧间相对速度，清空以防下一帧跳变）
            if(!mLastFrame.mTcw.empty() && mCurrentFrame.mnId != mnLastRelocFrameId)
            {
                mcv::Mat LastTwc = mcv::Mat::eye(4,4,MCV_32F);
                float Rwc[9];
                mLastFrame.GetRotationInverse(Rwc);
                mcv::Point3f Ow;
                mLastFrame.GetCameraCenter(Ow);
                LastTwc.at<float>(0,0)=Rwc[0]; LastTwc.at<float>(0,1)=Rwc[1]; LastTwc.at<float>(0,2)=Rwc[2];
                LastTwc.at<float>(1,0)=Rwc[3]; LastTwc.at<float>(1,1)=Rwc[4]; LastTwc.at<float>(1,2)=Rwc[5];
                LastTwc.at<float>(2,0)=Rwc[6]; LastTwc.at<float>(2,1)=Rwc[7]; LastTwc.at<float>(2,2)=Rwc[8];
                LastTwc.at<float>(0,3)=Ow.x;   LastTwc.at<float>(1,3)=Ow.y;   LastTwc.at<float>(2,3)=Ow.z;
                mVelocity = mCurrentFrame.mTcw*LastTwc;
            }
            else
            {
                mVelocity = mcv::Mat();
            }

            // 清理VO匹配：保留来自已加载地图的匹配点（它们通常没有KF观测）
            for(int i=0; i<mCurrentFrame.N; i++)
            {
                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
                if(!pMP) continue;
                if(pMP->mbFromLoadedMap) continue; // 保留，便于UI高亮与后续融合
                if(pMP->Observations()<1)
                {
                    mCurrentFrame.mvbOutlier[i] = false;
                    mCurrentFrame.mvpMapPoints[i]=nullptr;
                }
            }

            // 删除临时地图点
            for(list<MapPoint*>::iterator lit = mlpTemporalPoints.begin(), lend =  mlpTemporalPoints.end(); lit!=lend; lit++)
            {
                MapPoint* pMP = *lit;
                delete pMP;
            }
            mlpTemporalPoints.clear();

            // 检查是否需要插入新关键帧
            if(NeedNewKeyFrame())
            {
                VT_PROFILE_SCOPE("Tracking::CreateNewKeyFrame");
                CreateNewKeyFrame();
            }

            for(int i=0; i<mCurrentFrame.N;i++)
            {
                if(mCurrentFrame.mvpMapPoints[i] && mCurrentFrame.mvbOutlier[i])
                    mCurrentFrame.mvpMapPoints[i]=nullptr;
            }
        }

        // 更新连续丢失帧计数
        if(mState == OK)
            mConsecutiveLostFrames = 0;
        else if(mState == LOST)
            mConsecutiveLostFrames++;

        // 更新智能调度状态，供后台重定位线程读取
        mTrackingOK.store(mState == OK);

        // 如果相机丢失，进行自动打断与快速恢复
        if(mState==LOST)
        {
            // 多地图模式：如果丢失时间过长，创建新地图（子地图）或重置跟踪状态，确保无缝继续扫描
            if (mConsecutiveLostFrames > TRACKING_LOST_FRAMES_FOR_NEW_MAP)
            {
                if (mpMap->KeyFramesInMap() >= 2)
                {
                    if (mLastNewMapFrameId == 0 ||
                        mCurrentFrame.mnId >= mLastNewMapFrameId + TRACKING_NEW_MAP_COOLDOWN_FRAMES)
                    {
                        mpSystem->CreateNewMap();
                        mLastNewMapFrameId = mCurrentFrame.mnId;
                        mConsecutiveLostFrames = 0;
                        return;
                    }
                    // 冷却期内只等待重定位，不初始化新地图点
                    return;
                }
                else
                {
                    // 地图未初始化完成（< 2个关键帧），重置跟踪状态以切入 MonocularInitialization
                    mpLocalMapper->RequestReset();
                    mpLocalMapper->WaitForResetComplete();
                    PrepareForNewMap();
                    return;
                }
            }

        }

        if(!mCurrentFrame.mpReferenceKF)
            mCurrentFrame.mpReferenceKF = mpReferenceKF;

        mLastFrame = Frame(mCurrentFrame);

        // 更新内点数供后台线程智能调度使用（TrackLocalMap 已统计 mnMatchesInliers）
        mLastTrackingInliers.store(mnMatchesInliers);

        // 扫描点缓存供前台失跟回退使用。后台 PnP 只消费加载地图的快照。
        // 无加载点且扫描缓存已建好时，失效事件仍由 InvalidateRefCache 唤醒。
        bool needSnapshot;
        {
            std::lock_guard<std::mutex> lock(mMutexReloc);
            needSnapshot = mRefHasLoaded || mRefDesc.empty() || mRefCacheDirty.load();
            if (!needSnapshot) {
                mLastTimestamp = mCurrentFrame.mTimeStamp;
                mLastN = 0; // 仅缓存失效时禁止用旧快照配对新地图。
            }
        }
        if (needSnapshot) {
            mcv::Mat tempTcw = mCurrentFrame.mTcw.clone();
            // 描述子缓冲只读，换帧时整体替换
            mcv::Mat tempDesc = mCurrentFrame.mDescriptors;
            std::vector<mcv::KeyPoint> tempKeysUn = mCurrentFrame.mvKeysUn;
            // 逐关键点记录 SLAM 点深度，后台线程据此估计与加载地图的尺度比
            std::vector<float> tempDepth(mCurrentFrame.N, 0.0f);
            if(tempTcw.rows >= 3 && tempTcw.cols >= 4)
            {
                const float r20 = tempTcw.at<float>(2,0), r21 = tempTcw.at<float>(2,1), r22 = tempTcw.at<float>(2,2), t2 = tempTcw.at<float>(2,3);
                for(int i = 0; i < mCurrentFrame.N; ++i)
                {
                    MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
                    if(!pMP || mCurrentFrame.mvbOutlier[i] || pMP->mbFromLoadedMap || pMP->isBad()) continue;
                    mcv::Point3f Pw;
                    pMP->GetWorldPos(Pw);
                    const float z = r20 * Pw.x + r21 * Pw.y + r22 * Pw.z + t2;
                    if(z > 0.0f) tempDepth[i] = z;
                }
            }

            {
                std::unique_lock<std::mutex> lk(mMutexReloc);
                mcv::swap(mLastTcwSlam, tempTcw);
                mLastSlamDepth.swap(tempDepth);
                mcv::swap(mLastDesc, tempDesc);
                mLastKeysUn.swap(tempKeysUn);
                mLastCalibration = mCurrentFrame.mK.clone();
                mLastN = mCurrentFrame.N;
                mLastTimestamp = mCurrentFrame.mTimeStamp;
                // 生产新快照并唤醒后台线程
                mSnapSeqProduced++;
                mCvReloc.notify_all();
            }
        }
    }

    // 轨迹列表只保留最近 kMaxTrajectory 条（UpdateLastFrame 只读 back()）
    auto TrimTrajectory = [this]() {
        const size_t kMaxTrajectory = 64;
        while(mlRelativeFramePoses.size() > kMaxTrajectory) mlRelativeFramePoses.pop_front();
        while(mlpReferences.size() > kMaxTrajectory) mlpReferences.pop_front();
        while(mlFrameTimes.size() > kMaxTrajectory) mlFrameTimes.pop_front();
        while(mlbLost.size() > kMaxTrajectory) mlbLost.pop_front();
    };

    // 存储帧位姿信息以便检索完整的相机轨迹。
    if(!mCurrentFrame.mTcw.empty())
    {
        if(mCurrentFrame.mpReferenceKF){
            // 使用前校验参考关键帧有效性
            KeyFrame* pRefKF = mCurrentFrame.mpReferenceKF;
            if(!pRefKF || pRefKF->isBad())
            {
                // 如果参考关键帧无效，使用单位矩阵作为默认值
                mlRelativeFramePoses.push_back(mcv::Mat::eye(4,4,MCV_32F));
                mlpReferences.push_back(nullptr);
            }
            else
            {
                try {
                    // 读取逆位姿
                    float pw[16];
                    pRefKF->GetPoseInverse(pw);
                    mcv::Mat Pw(4,4,MCV_32F);
                    memcpy(Pw.data, pw, 16*sizeof(float));
                    mcv::Mat Tcr = mCurrentFrame.mTcw*Pw;
                    mlRelativeFramePoses.push_back(Tcr);
                    mlpReferences.push_back(mpReferenceKF);
                } catch (...) {
                    // 如果访问失败（例如 KeyFrame 已被销毁），使用默认值
                    mlRelativeFramePoses.push_back(mcv::Mat::eye(4,4,MCV_32F));
                    mlpReferences.push_back(nullptr);
                }
            }
        } else {
            mlRelativeFramePoses.push_back(mlRelativeFramePoses.empty()?mcv::Mat::eye(4,4,MCV_32F):mlRelativeFramePoses.back());
            mlpReferences.push_back(nullptr);
        }
        mlFrameTimes.push_back(mCurrentFrame.mTimeStamp);
        mlbLost.push_back(mState==LOST);
        TrimTrajectory();
    }
    else
    {
        // 如果跟踪丢失，确保列表非空再访问 back()
        if(!mlRelativeFramePoses.empty()) {
            mlRelativeFramePoses.push_back(mlRelativeFramePoses.back());
        } else {
            mlRelativeFramePoses.push_back(mcv::Mat::eye(4,4,MCV_32F));
        }
        if(!mlpReferences.empty()) {
            mlpReferences.push_back(mlpReferences.back());
        } else {
            mlpReferences.push_back(nullptr);
        }
        if(!mlFrameTimes.empty()) {
            mlFrameTimes.push_back(mlFrameTimes.back());
        } else {
            mlFrameTimes.push_back(mCurrentFrame.mTimeStamp);
        }
        mlbLost.push_back(mState==LOST);
        TrimTrajectory();
    }

}

void Tracking::MonocularInitialization()
{
    if((int)mCurrentFrame.mvKeys.size()<=INITIALIZER_MIN_TRACKED_POINTS) {
        mpInitializer.reset();
        mpInitializerBackup.reset();
        mbBackupPending = false;
        return;
    }
    auto useCurrentReference = [&]() {
        mInitialFrame = Frame(mCurrentFrame);
        mLastFrame = Frame(mCurrentFrame);
        mvbPrevMatched.resize(mCurrentFrame.mvKeysUn.size());
        for(size_t i=0; i<mCurrentFrame.mvKeysUn.size(); ++i)
            mvbPrevMatched[i]=mCurrentFrame.mvKeysUn[i].pt;
        mpInitializer.reset(new Initializer(mCurrentFrame, INITIALIZER_SIGMA, INITIALIZER_RANSAC_ITERS));
        mvIniMatches.clear();
    };
    auto useCurrentBackupReference = [&]() {
        mInitialBackupFrame = Frame(mCurrentFrame);
        mvbPrevMatchedBackup.resize(mCurrentFrame.mvKeysUn.size());
        for(size_t i=0; i<mCurrentFrame.mvKeysUn.size(); ++i)
            mvbPrevMatchedBackup[i]=mCurrentFrame.mvKeysUn[i].pt;
        mpInitializerBackup.reset(new Initializer(mCurrentFrame, INITIALIZER_SIGMA, INITIALIZER_RANSAC_ITERS));
        mvIniMatchesBackup.clear();
    };
    if(!mpInitializer) {
        useCurrentReference();
        return;
    }

    if(mbBackupPending) {
        useCurrentBackupReference();
        mbBackupPending = false;
    }

    ORBmatcher matcher(ORB_MATCHER_NNRATIO_MOTION,true);
    bool tryBackup = true;

    // 主参考：保留即时更新相位
    int nmatches = matcher.SearchForInitialization(mInitialFrame,mCurrentFrame,mvbPrevMatched,mvIniMatches,INITIALIZER_SEARCH_WINDOW,TRACKING_INIT_MIN_MATCHES);
    if(nmatches<TRACKING_INIT_MIN_MATCHES)
    {
        // 旧参考失配，当前帧已有足够特征，下一帧即可尝试匹配。
        useCurrentReference();
        // 备用参考按旧版延迟一帧相位建立：本帧不失配分支直接返回，下一帧建参考
        mbBackupPending = true;
        tryBackup = true;
    }
    else
    {
        bool parallaxOk = true;
        {
            float distSum = 0.0f;
            int validCount = 0;
            for(size_t i=0, iend=mvIniMatches.size(); i<iend; i++) {
                if(mvIniMatches[i]>=0) {
                    const mcv::KeyPoint &kp1 = mInitialFrame.mvKeysUn[i];
                    const mcv::KeyPoint &kp2 = mCurrentFrame.mvKeysUn[mvIniMatches[i]];
                    distSum += std::abs(kp1.pt.x - kp2.pt.x) + std::abs(kp1.pt.y - kp2.pt.y);
                    validCount++;
                }
            }
            if(validCount > 0 && (distSum / validCount) < INITIALIZER_MIN_PARALLAX_PX) {
                if(mCurrentFrame.mnId - mInitialFrame.mnId > 60) {
                    useCurrentReference();
                }
                parallaxOk = false;
            }
        }
        if(parallaxOk)
        {
            mLastInitAttemptTime = mCurrentFrame.mTimeStamp;
            mcv::Mat Rcw; mcv::Mat tcw;
            vector<bool> vbTriangulated;
            if(mpInitializer->Initialize(mCurrentFrame, mvIniMatches, Rcw, tcw, mvIniP3D, vbTriangulated))
            {
                for(size_t i=0, iend=mvIniMatches.size(); i<iend;i++)
                {
                    if(mvIniMatches[i]>=0 && !vbTriangulated[i])
                    {
                        mvIniMatches[i]=-1;
                        nmatches--;
                    }
                }
                mInitialFrame.SetPose(mcv::Mat::eye(4,4,MCV_32F));
                mcv::Mat Tcw = mcv::Mat::eye(4,4,MCV_32F);
                Rcw.copyTo(Tcw.rowRange(0,3).colRange(0,3));
                tcw.copyTo(Tcw.rowRange(0,3).col(3));
                mCurrentFrame.SetPose(Tcw);
                mpInitializerBackup.reset();
                mbBackupPending = false;
                CreateInitialMapMonocular();
                return;
            }
        }
    }

    // 备用参考：旧版延迟相位；只在主参考未能完成初始化时尝试
    if(tryBackup && mpInitializerBackup)
    {
        int nbm = matcher.SearchForInitialization(mInitialBackupFrame,mCurrentFrame,mvbPrevMatchedBackup,mvIniMatchesBackup,INITIALIZER_SEARCH_WINDOW,TRACKING_INIT_MIN_MATCHES);
        if(nbm < TRACKING_INIT_MIN_MATCHES)
        {
            mpInitializerBackup.reset();
            mbBackupPending = true;
            return;
        }
        bool parallaxOk = true;
        {
            float distSum = 0.0f;
            int validCount = 0;
            for(size_t i=0, iend=mvIniMatchesBackup.size(); i<iend; i++) {
                if(mvIniMatchesBackup[i]>=0) {
                    const mcv::KeyPoint &kp1 = mInitialBackupFrame.mvKeysUn[i];
                    const mcv::KeyPoint &kp2 = mCurrentFrame.mvKeysUn[mvIniMatchesBackup[i]];
                    distSum += std::abs(kp1.pt.x - kp2.pt.x) + std::abs(kp1.pt.y - kp2.pt.y);
                    validCount++;
                }
            }
            if(validCount > 0 && (distSum / validCount) < INITIALIZER_MIN_PARALLAX_PX) {
                if(mCurrentFrame.mnId - mInitialBackupFrame.mnId > 60) {
                    useCurrentBackupReference();
                }
                parallaxOk = false;
            }
        }
        if(parallaxOk)
        {
            mcv::Mat Rcw; mcv::Mat tcw;
            vector<bool> vbTriangulated;
            if(mpInitializerBackup->Initialize(mCurrentFrame, mvIniMatchesBackup, Rcw, tcw, mvIniP3DBackup, vbTriangulated))
            {
                for(size_t i=0, iend=mvIniMatchesBackup.size(); i<iend;i++)
                {
                    if(mvIniMatchesBackup[i]>=0 && !vbTriangulated[i])
                        mvIniMatchesBackup[i]=-1;
                }
                mInitialFrame = mInitialBackupFrame;
                mLastFrame = mInitialBackupFrame;
                mvIniMatches = mvIniMatchesBackup;
                mvIniP3D = mvIniP3DBackup;
                mInitialFrame.SetPose(mcv::Mat::eye(4,4,MCV_32F));
                mcv::Mat Tcw = mcv::Mat::eye(4,4,MCV_32F);
                Rcw.copyTo(Tcw.rowRange(0,3).colRange(0,3));
                tcw.copyTo(Tcw.rowRange(0,3).col(3));
                mCurrentFrame.SetPose(Tcw);
                mpInitializerBackup.reset();
                mbBackupPending = false;
                CreateInitialMapMonocular();
                return;
            }
        }
    }
}

void Tracking::CreateInitialMapMonocular()
{
    // 确保初始帧和当前帧有有效的位姿才能创建KeyFrame
    if(mInitialFrame.mTcw.empty() || mInitialFrame.mTcw.rows < 4 || mInitialFrame.mTcw.cols < 4){
        LOGE("创建初始单目地图: 初始帧位姿无效，无法创建关键帧");
        return;
    }
    if(mCurrentFrame.mTcw.empty() || mCurrentFrame.mTcw.rows < 4 || mCurrentFrame.mTcw.cols < 4){
        LOGE("创建初始单目地图: 当前帧位姿无效，无法创建关键帧");
        return;
    }

    KeyFrame* pKFini = new KeyFrame(mInitialFrame,mpMap,mpKeyFrameDB);
    KeyFrame* pKFcur = new KeyFrame(mCurrentFrame,mpMap,mpKeyFrameDB);

    // 插入关键帧与地图点到地图中
    {
        std::unique_lock<std::mutex> lock(mpMap->mMutexMapUpdate);
        mpMap->AddKeyFrame(pKFini);
        mpMap->AddKeyFrame(pKFcur);

        // 创建地图点并与关键帧关联
        for(size_t i=0; i<mvIniMatches.size();i++)
        {
            if(mvIniMatches[i]<0)
                continue;

            // 创建地图点
            mcv::Mat worldPos(mvIniP3D[i]);

            MapPoint* pMP = new MapPoint(worldPos,pKFcur,mpMap);

            pKFini->AddMapPoint(pMP,i);
            pKFcur->AddMapPoint(pMP,mvIniMatches[i]);

            pMP->AddObservation(pKFini,i);
            pMP->AddObservation(pKFcur,mvIniMatches[i]);

            pMP->ComputeDistinctiveDescriptors();
            pMP->UpdateNormalAndDepth();

            // 填充当前帧结构
            mCurrentFrame.mvpMapPoints[mvIniMatches[i]] = pMP;
            mCurrentFrame.mvbOutlier[mvIniMatches[i]] = false;

            // 添加到地图
            mpMap->AddMapPoint(pMP);
        }
    }

    // 更新连接关系
    pKFini->UpdateConnections();
    pKFcur->UpdateConnections();

    // 初始化BA：确保初始地图精度与后续帧跟踪稳定性
    Optimizer::GlobalBundleAdjustemnt(mpMap, GBA_INIT_ITERATIONS);

    // 设置中位深度为1
    float medianDepth = pKFini->ComputeSceneMedianDepth(TRIANGULATION_DEPTH_PERCENTILE);
    if (!(medianDepth >= std::numeric_limits<float>::min()) || pKFcur->TrackedMapPoints(1)<INITIALIZER_MIN_TRIANGULATED)
    {
        Reset();
        return;
    }

    const float invMedianDepth = 1.f/medianDepth;
    mcv::Mat Tc2w = pKFcur->GetPose();
    // 视图赋值仅重绑临时对象头，不会写回原矩阵，平移列需用 copyTo 写入
    mcv::Mat tScaled = Tc2w.col(3).rowRange(0,3)*invMedianDepth;
    tScaled.copyTo(Tc2w.col(3).rowRange(0,3));
    pKFcur->SetPose(Tc2w);

    // 缩放点
    vector<MapPoint*> vpAllMapPoints = pKFini->GetMapPointMatches();
    for(size_t iMP=0; iMP<vpAllMapPoints.size(); iMP++)
    {
        if(vpAllMapPoints[iMP])
        {
            MapPoint* pMP = vpAllMapPoints[iMP];
            // 读取并就地覆写
            mcv::Point3f p3w;
            pMP->GetWorldPos(p3w);
            pMP->SetWorldPos(mcv::Point3f(p3w.x*invMedianDepth,
                                         p3w.y*invMedianDepth,
                                         p3w.z*invMedianDepth));
            pMP->UpdateNormalAndDepth();
        }
    }

    mpLocalMapper->InsertKeyFrame(pKFini);
    mpLocalMapper->InsertKeyFrame(pKFcur);

    mCurrentFrame.SetPose(pKFcur->GetPose());
    mnLastKeyFrameId=mCurrentFrame.mnId;
    mpLastKeyFrame = pKFcur;

    mvpLocalKeyFrames.push_back(pKFcur);
    mvpLocalKeyFrames.push_back(pKFini);
    mvpLocalMapPoints=mpMap->GetAllMapPoints();
    mpReferenceKF = pKFcur;
    mCurrentFrame.mpReferenceKF = pKFcur;

    mLastFrame = Frame(mCurrentFrame);

    pKFini->SetOrigin(true);
    mpMap->mvpKeyFrameOrigins.push_back(pKFini);

    mState=OK;
}

void Tracking::CheckReplacedInLastFrame()
{
    for(int i =0; i<mLastFrame.N; i++)
    {
        MapPoint* pMP = mLastFrame.mvpMapPoints[i];

        if(pMP)
        {
            MapPoint* pRep = pMP->GetReplaced();
            if(pRep)
            {
                mLastFrame.mvpMapPoints[i] = pRep;
            }
        }
    }
}

bool Tracking::TrackReferenceKeyFrame()
{
    // 参考跟踪需要有效关键帧和上一帧位姿。
    if(!mpReferenceKF || mpReferenceKF->isBad()) return false;
    if(mLastFrame.mTcw.empty()) return false;

    // 通过 HBST 匹配参考关键帧，以上一帧位姿作为当前帧优化的初值。
    ORBmatcher matcher(ORB_MATCHER_NNRATIO_REFKF,true);
    vector<MapPoint*> vpMapPointMatches;

    int nmatches = matcher.SearchByHBST(mpReferenceKF,mCurrentFrame,vpMapPointMatches);

    if(nmatches<TRACKING_REFKF_MIN_MATCHES)
        return false;

    mCurrentFrame.mvpMapPoints = vpMapPointMatches;
    mCurrentFrame.SetPose(mLastFrame.mTcw);

    Optimizer::PoseOptimization(&mCurrentFrame);

    // 丢弃离群值
    int nmatchesMap = 0;
    for(int i =0; i<mCurrentFrame.N; i++)
    {
        if(mCurrentFrame.mvpMapPoints[i])
        {
            if(mCurrentFrame.mvbOutlier[i])
            {
                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];

                mCurrentFrame.mvpMapPoints[i]=nullptr;
                mCurrentFrame.mvbOutlier[i]=false;
                pMP->mbTrackInView = false;
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                nmatches--;
            }
            // 加载的地图点没有 Observations，但仍应计入匹配数
            else if(mCurrentFrame.mvpMapPoints[i]->mbFromLoadedMap ||
                    mCurrentFrame.mvpMapPoints[i]->Observations()>0)
                nmatchesMap++;
        }
    }

    return nmatchesMap>=TRACKING_SUCCESS_LOADED;
}

void Tracking::UpdateLastFrame()
{
    // 根据参考关键帧更新位姿
    KeyFrame* pRef = mLastFrame.mpReferenceKF;

    // 确保列表非空再访问 back()
    mcv::Mat Tlr;
    if(!mlRelativeFramePoses.empty()) {
        Tlr = mlRelativeFramePoses.back();
    } else {
        Tlr = mcv::Mat::eye(4,4,MCV_32F);
    }

    // 确保参考关键帧有效
    if(!pRef) {
        return;
    }

    // 读取位姿
    float poseF[16];
    if(pRef->isBad()) {
        return;
    }
    pRef->GetPose(poseF);
    mcv::Mat T_ref_pose(4,4,MCV_32F);
    memcpy(T_ref_pose.data, poseF, 16*sizeof(float));

    mLastFrame.SetPose(Tlr * T_ref_pose);

    // 单目模式不需要创建视觉里程计地图点
    if(mnLastKeyFrameId==mLastFrame.mnId || !mbOnlyTracking)
        return;
}

bool Tracking::TrackWithMotionModel()
{
    // 防御性检查：确保跟踪状态正常
    if(mState != OK)
        return false;
    if(mLastFrame.mTcw.empty())
        return false;

    ORBmatcher matcher(ORB_MATCHER_NNRATIO_MOTION,true);

    // 根据参考关键帧更新上一帧位姿
    UpdateLastFrame();

    if(mVelocity.empty())
        mCurrentFrame.SetPose(mLastFrame.mTcw);
    else
        mCurrentFrame.SetPose(mVelocity*mLastFrame.mTcw);

    fill(mCurrentFrame.mvpMapPoints.begin(),mCurrentFrame.mvpMapPoints.end(),nullptr);

    // 投影上一帧中看到的点
    int th = TRACKING_MOTION_SEARCH_TH; // 单目模式使用15像素阈值
    int nmatches = matcher.SearchByProjection(mCurrentFrame,mLastFrame,th,true);

    // 如果匹配点较少，使用更宽的窗口搜索
    if(nmatches<TRACKING_MOTION_MIN_MATCHES)
    {
        fill(mCurrentFrame.mvpMapPoints.begin(),mCurrentFrame.mvpMapPoints.end(),nullptr);
        nmatches = matcher.SearchByProjection(mCurrentFrame,mLastFrame,2*th,mSensor==System::MONOCULAR);
    }

    if(nmatches<TRACKING_MOTION_MIN_MATCHES)
        return false;

    // 使用所有匹配点优化帧位姿
    Optimizer::PoseOptimization(&mCurrentFrame);

    // 丢弃离群点
    int nmatchesMap = 0;
    for(int i =0; i<mCurrentFrame.N; i++)
    {
        if(mCurrentFrame.mvpMapPoints[i])
        {
            if(mCurrentFrame.mvbOutlier[i])
            {
                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];

                mCurrentFrame.mvpMapPoints[i]=nullptr;
                mCurrentFrame.mvbOutlier[i]=false;
                pMP->mbTrackInView = false;
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                nmatches--;
            }
            // 加载的地图点没有 Observations，但仍应计入匹配数
            else if(mCurrentFrame.mvpMapPoints[i]->mbFromLoadedMap ||
                    mCurrentFrame.mvpMapPoints[i]->Observations()>0)
                nmatchesMap++;
        }
    }

    if(mbOnlyTracking)
    {
        mbVO = nmatchesMap<TRACKING_VO_MIN_MATCHES;
        return nmatches>TRACKING_MOTION_MIN_MATCHES;
    }

    return nmatchesMap>=TRACKING_SUCCESS_LOADED;
}

bool Tracking::TrackLocalMap()
{
    {
        VT_PROFILE_SCOPE("TLM_UpdateLocalMap");
        UpdateLocalMap();
    }

    // 等待SLAM建立一定规模的新地图（稳定）后，再尝试混合已加载的地图点。
    if((int)mvpLocalMapPoints.size()<LOCAL_MAP_SUPPLEMENT_TRIGGER)
    {
        VT_PROFILE_SCOPE("TLM_Supplement");
        // 此时跳过全局搜索，符合"先建图稳了再匹配"的逻辑
        bool bSkipGlobalWithLoadedMap = (mpMap->MapPointsInMap() > TRACKING_SKIP_GLOBAL_MAX_MPS && mpMap->KeyFramesInMap() < TRACKING_SKIP_GLOBAL_MAX_KFS && !mbHaveMapAlign);

        if(!bSkipGlobalWithLoadedMap)
        {
            const vector<MapPoint*> allMPs = mpMap->GetAllMapPoints();
            int added=0;
            for (size_t i = 0; i < allMPs.size() && added < LOCAL_MAP_SUPPLEMENT_COUNT; i++)
            {
                MapPoint *p = allMPs[i];
                if (!p || p->isBad())
                    continue;
                if (p->mnTrackReferenceForFrame == mCurrentFrame.mnId)
                    continue;

                mvpLocalMapPoints.push_back(p);
                p->mnTrackReferenceForFrame = mCurrentFrame.mnId;
                added++;
            }
        }
    }

    {
        VT_PROFILE_SCOPE("TLM_SearchLocalPoints");
        SearchLocalPoints();
    }

    // 优化位姿
    {
        VT_PROFILE_SCOPE("TLM_PoseOpt");
        Optimizer::PoseOptimization(&mCurrentFrame);
    }

    // 若地图中没有任何关键帧或当前没有参考关键帧，则在匹配充分时自举一个关键帧，恢复/继续建图
    {
        const int nKFs = mpMap->KeyFramesInMap();
        if((nKFs==0 || mpReferenceKF==nullptr)){
            int validMatches = 0;
            for(int i=0;i<mCurrentFrame.N;i++){ if(mCurrentFrame.mvpMapPoints[i] && !mCurrentFrame.mvbOutlier[i]) validMatches++; }
            if(validMatches>=BOOTSTRAP_KF_MIN_MATCHES){
                // 确保mCurrentFrame有有效的位姿才能创建KeyFrame
                // Reset后或LoadMap后，mTcw可能为空或无效，必须检查
                if(mCurrentFrame.mTcw.empty() || mCurrentFrame.mTcw.rows < 4 || mCurrentFrame.mTcw.cols < 4){
                    LOGW("局部地图跟踪: 无法创建关键帧，当前帧位姿无效 (empty=%d, rows=%d, cols=%d)",
                         mCurrentFrame.mTcw.empty()?1:0,
                         mCurrentFrame.mTcw.empty()?0:mCurrentFrame.mTcw.rows,
                         mCurrentFrame.mTcw.empty()?0:mCurrentFrame.mTcw.cols);
                    // 不创建KeyFrame，等待下一帧有有效位姿
                } else {
                    KeyFrame* pKFcur = new KeyFrame(mCurrentFrame, mpMap, mpKeyFrameDB);
                    for(int i=0; i<mCurrentFrame.N; i++){
                        MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
                        if(!pMP || pMP->isBad()) continue;
                        pKFcur->AddMapPoint(pMP, i);
                        pMP->AddObservation(pKFcur, i);
                    }
                    mpMap->AddKeyFrame(pKFcur);
                    pKFcur->UpdateConnections();
                    mpLocalMapper->InsertKeyFrame(pKFcur);
                    mpReferenceKF = pKFcur;
                    mCurrentFrame.mpReferenceKF = pKFcur;
                    mpLastKeyFrame = pKFcur;
                    mnLastKeyFrameId = mCurrentFrame.mnId;
                }
            }
        }
    }
    // 消费异步对齐结果（如果更好/更新），然后进行柔和融合
    {
        if(mMapSwitchCooldownFrames > 0) mMapSwitchCooldownFrames--;
        RelocAlignResult res;
        if(TryConsumeRelocAlignment(res)){
            // 检查对齐结果的置信度和inliers数量，只有高质量匹配才接受
            const float minConfidence = RELOC_MIN_CONFIDENCE_FOR_ALIGN;
            const int minInliers = RELOC_MIN_INLIERS_FOR_ALIGN;
            if(res.confidence >= minConfidence && res.inliers >= minInliers){
                const int curMapId = mnCurrentMapId.load();

                auto applyAlign = [&](const RelocAlignResult &a){
                    std::unique_lock<std::mutex> lk(mMutexReloc);
                    if (!mbHaveMapAlign || curMapId != a.mapId || mSmoothedT_slam_from_map.empty()) {
                        mSmoothedT_slam_from_map = a.T_slam_from_map.clone();
                        mT_slam_from_map = mSmoothedT_slam_from_map;
                        mAlignScale = a.scale;
                        ++mAlignUpdateCount;
                    } else {
                        SmoothAlignmentLocked(a.T_slam_from_map,a.scale,a.inliers,a.confidence);
                    }
                    mbHaveMapAlign = true;
                    mAlignConfidence = a.confidence;
                    mLastAlignTs = a.ts;
                    mnCurrentMapId = a.mapId;
                    mLastAcceptedAlignInliers = a.inliers;
                    mPendingMapId = -1;
                    mPendingMapCount = 0;
                    mNoCurMapLoadedInliersFrames = 0;

                    if(mAlignConfidence >= RELOC_STRONG_BIND_CONFIDENCE && !mCurrentFrame.mTcw.empty()){
                        // 与 BindLoadedMapPointsUsingSnapshots 统一为标量投影路径。
                        mcv::Mat Tcw_map = ComposeAligned(mCurrentFrame.mTcw, mT_slam_from_map, mAlignScale);
                        float Rm[9], tm[3];
                        for(int r=0;r<3;++r){
                            Rm[r*3+0]=Tcw_map.at<float>(r,0);
                            Rm[r*3+1]=Tcw_map.at<float>(r,1);
                            Rm[r*3+2]=Tcw_map.at<float>(r,2);
                            tm[r]=Tcw_map.at<float>(r,3);
                        }
                        // 已处外层 lk(mMutexReloc) 保护下，直接读取快照指针
                        std::shared_ptr<const std::vector<RefMPSnapshot>> refSnapsStrong = mpRefSnapshots;
                        std::shared_ptr<const std::vector<MapPoint*>> refMPsStrong = mpRefIdxToMP;
                        int activeMapId = a.mapId;

                        // 使用空间网格检索相机周边的候选地图点
                        std::vector<int> alignGridCandidates;
                        bool useAlignGrid = false;
                        if(mRefGrid.nCols > 0) {
                            mcv::Mat RwcM = Tcw_map.rowRange(0,3).colRange(0,3).t();
                            mcv::Mat twcM = -RwcM * Tcw_map.rowRange(0,3).col(3);
                            mcv::Point3f Ow_map(twcM.at<float>(0), twcM.at<float>(1), twcM.at<float>(2));
                            mRefGrid.GetCandidatesInBBox(Ow_map, TRACKING_GRID_SEARCH_RADIUS, alignGridCandidates);
                            useAlignGrid = true;
                        }
                        lk.unlock();

                        int strongBinds = 0;
                        const size_t nCandidates = useAlignGrid ? alignGridCandidates.size() : (refSnapsStrong ? refSnapsStrong->size() : 0);
                        for(size_t c = 0; c < nCandidates; ++c){
                            size_t i = useAlignGrid ? (size_t)alignGridCandidates[c] : c;
                            if(!refSnapsStrong || i >= refSnapsStrong->size()) continue;
                            const RefMPSnapshot &s = (*refSnapsStrong)[i];
                            if(s.mapId != activeMapId) continue;

                            float u=0.f, v=0.f, Z=0.f;
                            ProjectPwWithRTK(Rm, tm, s.Pw,
                                             mCurrentFrame.fx, mCurrentFrame.fy,
                                             mCurrentFrame.cx, mCurrentFrame.cy, u, v, Z);
                            if(Z<=0) continue;
                            if(u<0 || u>=mCurrentFrame.mnMaxX || v<0 || v>=mCurrentFrame.mnMaxY) continue;

                            const float searchRadius = RELOC_PROJ_SEARCH_RADIUS;
                            // 半径搜索
                            static thread_local std::vector<size_t> s_alignIndices;
                            s_alignIndices.clear();
                            mCurrentFrame.GetFeaturesInArea(u, v, searchRadius, s_alignIndices);
                            const vector<size_t>& vIndices = s_alignIndices;
                            if(vIndices.empty()) continue;

                            int bestIdx=-1;
                            float bestDist2 = searchRadius * searchRadius;

                            for(size_t j : vIndices){
                                if(mCurrentFrame.mvpMapPoints[j]) continue;
                                const mcv::KeyPoint &kp = mCurrentFrame.mvKeysUn[j];
                                float du = kp.pt.x - u, dv = kp.pt.y - v;
                                float d2 = du*du+dv*dv;
                                if(d2 < bestDist2){ bestDist2=d2; bestIdx=(int)j; }
                            }

                            if(bestIdx>=0){
                                MapPoint* pBind = nullptr;
                                if(refMPsStrong && i < refMPsStrong->size()) pBind = (*refMPsStrong)[i];
                                if(pBind && !pBind->isBad()){
                                    mCurrentFrame.mvpMapPoints[bestIdx] = pBind;
                                    strongBinds++;
                                    if(strongBinds >= mCfgMaxProjBinds) break;
                                }
                            }
                        }
                    }
                };

                if(!mbHaveMapAlign || res.mapId == curMapId){
                    applyAlign(res);
                } else {
                    if(mMapSwitchCooldownFrames > 0){
                        mPendingMapId = -1;
                        mPendingMapCount = 0;
                    } else {
                        if(mPendingMapId != res.mapId){
                            mPendingMapId = res.mapId;
                            mPendingMapCount = 1;
                            mPendingAlign = res;
                        } else {
                            mPendingMapCount++;
                            if(res.inliers > mPendingAlign.inliers || res.confidence > mPendingAlign.confidence){
                                mPendingAlign = res;
                            }
                        }

                        const int needCount = MAP_SWITCH_THRESHOLD;
                        const int needInliers = std::max(MAP_SWITCH_MIN_INLIERS, (int)std::ceil(std::max(1.0f, (float)mLastAcceptedAlignInliers) * MAP_SWITCH_INLIERS_FACTOR));
                        if(mPendingMapCount >= needCount && mPendingAlign.inliers >= needInliers){
                            const int newMapId = mPendingAlign.mapId;
                            const int confirmCount = mPendingMapCount;
                            const int confirmInliers = mPendingAlign.inliers;
                            applyAlign(mPendingAlign);
                            mMapSwitchCooldownFrames = MAP_SWITCH_COOLDOWN_FRAMES;
                        }
                    }
                }
            } else {
                // 不清除已有对齐状态，但拒绝新的低质量对齐
            }
        }
    }
    // 利用快照进行快速绑定
    BindLoadedMapPointsUsingSnapshots();
    // 对齐存在时，连续失败的宽限策略：如果上帧成功，这一帧边缘内点稍低允许通过一次
    if(mbHaveMapAlign){
        if(mnMatchesInliers>=CONSECUTIVE_FAIL_INLIERS_BASELINE) mConsecutiveFail=0; else mConsecutiveFail++;
    } else {
        mConsecutiveFail=0;
    }
    mnMatchesInliers = 0;
    mnLocalMatchesInliers = 0;
    mnLoadedMapInliers = 0;

    // 统计匹配到加载点的数量，作为置信度来源
    int mnLoadedMapInliersCurMap = 0;
    const int curMapIdForCount = mnCurrentMapId.load();

    // 更新地图点统计信息
    for(int i=0; i<mCurrentFrame.N; i++)
    {
        if(mCurrentFrame.mvpMapPoints[i])
        {
            if(!mCurrentFrame.mvbOutlier[i])
            {
                mCurrentFrame.mvpMapPoints[i]->IncreaseFound();
                if(mCurrentFrame.mvpMapPoints[i]->mbFromLoadedMap){
                    mnLoadedMapInliers++;
                    if(mCurrentFrame.mvpMapPoints[i]->mnMapId == curMapIdForCount)
                        mnLoadedMapInliersCurMap++;
                } else {
                    mnLocalMatchesInliers++;
                }
                if(!mbOnlyTracking)
                {
                    // 加载的地图点没有Observations，但仍应计入匹配数。对于加载的地图点，跳过Observations检查
                    if(mCurrentFrame.mvpMapPoints[i]->mbFromLoadedMap ||
                       mCurrentFrame.mvpMapPoints[i]->Observations()>0)
                        mnMatchesInliers++;
                }
                else
                    mnMatchesInliers++;
            }

        }
    }

    if(mbHaveMapAlign){
        if(mnLoadedMapInliersCurMap < RELOC_KEEP_ALIGN_MIN_CURMAP_INLIERS) {
            // 连续低于阈值超过宽限帧数才丢弃对齐；单帧转出覆盖区不清对齐
            if(++mNoCurMapLoadedInliersFrames > RELOC_KEEP_ALIGN_GRACE_FRAMES) {
                ClearMapAlignment();
            }
        } else {
            mNoCurMapLoadedInliersFrames = 0;
        }
    } else {
        mNoCurMapLoadedInliersFrames = 0;
    }

    // 跟踪成功判据：放宽阈值，降低过早丢失概率
    int thStrict = TRACKING_SUCCESS_STRICT;
    int thLoose = TRACKING_SUCCESS_LOOSE;
    int thLoaded = TRACKING_SUCCESS_LOADED;

    // 若已有地图对齐，进一步放宽阈值，确保持续跟踪
    if(mbHaveMapAlign){ thStrict = ALIGNED_STRICT_INLIERS_OVERRIDE; }
    if(mCurrentFrame.mnId < mnLastRelocFrameId + RELOC_STRICT_CHECK_WINDOW && mnMatchesInliers < thStrict)
        return false;

    if(mbHaveMapAlign){
        // 对齐后采用宽松阈值，维持跟踪连续
        if(mnMatchesInliers>=thLoose) return true;
        if(mnLoadedMapInliers >= thLoaded) return true; // 加载点也可判定为成功
        if(mConsecutiveFail<=TRACKING_MAX_CONSECUTIVE_FAIL) return true;
        return false;
    }else{
        // 未对齐时，如果有足够的加载点匹配，判定跟踪成功
        if(mnLoadedMapInliers >= thLoaded) return true;
        // 正常建图跟踪
        return mnMatchesInliers >= thLoose;
    }
}

bool Tracking::NeedNewKeyFrame()
{
    if(mbOnlyTracking)
        return false;

    // 如果局部建图被回环闭合冻结，则不插入关键帧
    if(mpLocalMapper->isStopped() || mpLocalMapper->stopRequested())
        return false;

    const int nKFs = mpMap->KeyFramesInMap();

    // 参考关键帧中跟踪的地图点
    int nMinObs = REFKF_MIN_OBSERVATIONS;
    if(nKFs<=NEW_MAP_KF_COUNT)
        nMinObs=MAPPOINT_MIN_OBSERVATIONS_MONO;
    if(mpReferenceKF==nullptr) return false;
    int nRefMatches = mpReferenceKF->TrackedMapPoints(nMinObs);

    // 局部建图是否可接收关键帧
    bool bLocalMappingIdle = mpLocalMapper->AcceptKeyFrames();

    // 单目模式不需要检查近距离点
    bool bNeedToInsertClose = false;

    // 参考关键帧跟踪的匹配比率阈值
    float thRefRatio = TRACKING_KF_REF_RATIO;
    if(nKFs<2)
        thRefRatio = TRACKING_KF_NEWMAP_RATIO;

    if(mSensor==System::MONOCULAR)
        thRefRatio = TRACKING_KF_MONO_RATIO;

    // 单目模式运动位移与几何视差检测
    bool bEnoughMotion = true;
    if(mSensor == System::MONOCULAR && nKFs > NEW_MAP_KF_COUNT && !mCurrentFrame.mTcw.empty() && mpReferenceKF)
    {
        mcv::Point3f OwCurr;
        mCurrentFrame.GetCameraCenter(OwCurr);
        mcv::Point3f OwRef;
        mpReferenceKF->GetCameraCenter(OwRef);
        float dx = OwCurr.x - OwRef.x;
        float dy = OwCurr.y - OwRef.y;
        float dz = OwCurr.z - OwRef.z;
        float dist = std::sqrt(dx*dx + dy*dy + dz*dz);

        float medianDepth = mpReferenceKF->ComputeSceneMedianDepth(TRIANGULATION_DEPTH_PERCENTILE);
        if(medianDepth <= TRACKING_MIN_SCENE_DEPTH) medianDepth = 1.0f;
        float transRatio = dist / medianDepth;

        float rotRad = 0.0f;
        if(mCurrentFrame.mTcw.rows >= 3 && mCurrentFrame.mTcw.cols >= 3)
        {
            mcv::Mat Rcw = mCurrentFrame.mTcw.rowRange(0,3).colRange(0,3);
            float RcwRef[9];
            mpReferenceKF->GetRotation(RcwRef);
            float r00 = Rcw.at<float>(0,0)*RcwRef[0] + Rcw.at<float>(0,1)*RcwRef[1] + Rcw.at<float>(0,2)*RcwRef[2];
            float r11 = Rcw.at<float>(1,0)*RcwRef[3] + Rcw.at<float>(1,1)*RcwRef[4] + Rcw.at<float>(1,2)*RcwRef[5];
            float r22 = Rcw.at<float>(2,0)*RcwRef[6] + Rcw.at<float>(2,1)*RcwRef[7] + Rcw.at<float>(2,2)*RcwRef[8];
            float tr = r00 + r11 + r22;
            float cosTheta = std::max(-1.0f, std::min(1.0f, (tr - 1.0f) * 0.5f));
            rotRad = std::acos(cosTheta);
        }

        bEnoughMotion = (transRatio >= TRACKING_KF_MIN_TRANS_RATIO || rotRad >= TRACKING_KF_MIN_ROT_RAD);
    }

    // 如果从上次重定位以来在冷却期且未产生有效运动视差，暂缓插帧；一旦具备充沛运动视差则允许立即插帧建图，防止视野移出旧关键帧导致断流丢失
    if(mCurrentFrame.mnId < mnLastRelocFrameId + RELOC_POST_KF_COOLDOWN && !bEnoughMotion && nKFs > mMaxFrames)
        return false;

    // 帧间隔判定
    const bool bFrameGapOK = (mCurrentFrame.mnId >= mnLastKeyFrameId + mMinFrames);
    // 条件1：从上次关键帧插入以来已过去超过"MaxFrames"
    const bool c1a = (mCurrentFrame.mnId >= mnLastKeyFrameId + mMaxFrames);
    // 初期建图特例：如果地图中只有很少关键帧，强制放宽闲置要求，允许频繁插入以迅速扩大地图
    const bool c1_init = (nKFs <= NEW_MAP_KF_COUNT && bFrameGapOK);
    // 跟踪有效内点数判定
    const int inliersForDecision = (mnLoadedMapInliers > 0 && mnLocalMatchesInliers > 0) ? mnLocalMatchesInliers : mnMatchesInliers;
    // 条件2: 跟踪特征点衰减维护（需要插入新关键帧以维持跟踪连续性）
    const bool c2_decay = ((inliersForDecision < nRefMatches*thRefRatio || bNeedToInsertClose) && mnMatchesInliers >= TRACKING_SUCCESS_LOADED);

    // 综合初期快速成图(c1_init)、最大间隔保底(c1a)与视差衰减约束(c2_decay)判断是否插入关键帧
    const bool bNeedKeyFrame = c1_init || c1a || (bFrameGapOK && bEnoughMotion && c2_decay);

    if (bNeedKeyFrame)
    {
        // 如果建图接受关键帧（空闲），则直接插入关键帧
        if (bLocalMappingIdle)
        {
            return true;
        }
        else
        {
            if (mSensor != System::MONOCULAR || nKFs <= NEW_MAP_KF_COUNT)
            {
                mpLocalMapper->InterruptBA();
                if (mpLocalMapper->KeyframesInQueue() < KEYFRAME_QUEUE_ACCEPT_LIMIT)
                    return true;
                else
                    return false;
            }
            else
            {
                // 建图线程繁忙时仅在内点严重衰减且队列为空时中断BA紧急插帧，其余情况等待后台局部BA充分收敛以保证点云重建质量
                const bool bUrgentTrackingRisk = (inliersForDecision < nRefMatches * 0.5f);
                if (mpLocalMapper->KeyframesInQueue() == 0 && bUrgentTrackingRisk)
                {
                    mpLocalMapper->InterruptBA();
                    return true;
                }
                else
                {
                    return false;
                }
            }
        }
    }
    else
        return false;
}

void Tracking::CreateNewKeyFrame()
{
    if(!mpLocalMapper->SetNotStop(true))
        return;

    // 确保mCurrentFrame有有效的位姿才能创建KeyFrame
    // Reset后或LoadMap后，mTcw可能为空或无效
    if (mCurrentFrame.mTcw.empty() || mCurrentFrame.mTcw.rows < 4 || mCurrentFrame.mTcw.cols < 4)
    {
        LOGW("创建新关键帧: 无法创建关键帧，当前帧位姿无效 (empty=%d, rows=%d, cols=%d)",
             mCurrentFrame.mTcw.empty() ? 1 : 0,
             mCurrentFrame.mTcw.empty() ? 0 : mCurrentFrame.mTcw.rows,
             mCurrentFrame.mTcw.empty() ? 0 : mCurrentFrame.mTcw.cols);
        mpLocalMapper->SetNotStop(false);
        return;
    }

    KeyFrame* pKF = new KeyFrame(mCurrentFrame,mpMap,mpKeyFrameDB);

    mpReferenceKF = pKF;
    mCurrentFrame.mpReferenceKF = pKF;

    mpMap->OwnPendingKeyFrame(pKF);
    mpLocalMapper->InsertKeyFrame(pKF);

    mpLocalMapper->SetNotStop(false);

    mnLastKeyFrameId = mCurrentFrame.mnId;
    mpLastKeyFrame = pKF;
}

void Tracking::SearchLocalPoints()
{
    // 跳过已匹配的地图点
    for(vector<MapPoint*>::iterator vit=mCurrentFrame.mvpMapPoints.begin(), vend=mCurrentFrame.mvpMapPoints.end(); vit!=vend; vit++)
    {
        MapPoint* pMP = *vit;
        if(pMP)
        {
            if(pMP->isBad())
            {
                *vit = nullptr;
            }
            else
            {
                pMP->IncreaseVisible();
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                pMP->mbTrackInView = false;
            }
        }
    }

    int nToMatch=0;
    bool visibleLoaded = false;

    // 投影帧中的点并检查其可见性
    for(vector<MapPoint*>::iterator vit=mvpLocalMapPoints.begin(), vend=mvpLocalMapPoints.end(); vit!=vend; vit++)
    {
        MapPoint* pMP = *vit;
        if(pMP->mnLastFrameSeen == mCurrentFrame.mnId)
            continue;
        if(pMP->isBad())
            continue;
        // 投影（这会填充用于匹配的MapPoint变量）
        if(mCurrentFrame.isInFrustum(pMP,FRUSTUM_VISIBILITY_TH))
        {
            pMP->IncreaseVisible();
            visibleLoaded |= pMP->mbFromLoadedMap;
            nToMatch++;
        }
    }

    if(nToMatch>0)
    {
        ORBmatcher matcher(ORB_MATCHER_NNRATIO_LOCAL);
        int th;

        // 动态搜索半径：根据跟踪状态自适应调整
        if (mState == LOST) {
            // 丢失状态：用最大搜索半径提高找回概率
            th = TRACKING_LOCAL_SEARCH_TH_LOST;
        } else if (mCurrentFrame.mnId < mnLastRelocFrameId + RELOC_POST_FRAMES_WINDOW) {
            // 重定位后短期内：中等搜索半径快速建立匹配
            th = TRACKING_LOCAL_SEARCH_TH_RELOC;
        } else {
            // 正常跟踪：标准搜索半径
            th = TRACKING_LOCAL_SEARCH_TH;
        }

        // 本帧实际使用的动态搜索半径
        mDynamicSearchTh = static_cast<float>(th);

        // 先进行常规描述子匹配
        matcher.SearchByProjection(mCurrentFrame,mvpLocalMapPoints,th);

        if (!visibleLoaded) return;
        // 对已加载地图中无描述子的点按投影位置补充匹配
        const int totalKeys = mCurrentFrame.N;
        int additionalMatches = 0;
        // 额外匹配上限，让已加载地图点更充分地参与跟踪
        const int maxAdditionalMatches = mbHaveMapAlign ? LOADED_MATCH_MAX_ALIGNED : LOADED_MATCH_MAX;

        for(size_t idx=0; idx<mvpLocalMapPoints.size(); idx++)
        {
            if(additionalMatches >= maxAdditionalMatches) break;

            MapPoint* pMP = mvpLocalMapPoints[idx];
            if(!pMP || pMP->isBad()) continue;
            if(!pMP->mbFromLoadedMap) continue;
            if(pMP->HasDescriptor()) continue; // 已有描述子交给常规匹配
            if(!pMP->mbTrackInView) continue; // 需要在视野内

            const float u = pMP->mTrackProjX;
            const float v = pMP->mTrackProjY;
            const int predictedLevel = pMP->mnTrackScaleLevel;
            // 在已对齐时适当放宽半径以提高召回率，否则使用默认
            float radiusScale = mbHaveMapAlign ? LOADED_MATCH_RADIUS_SCALE_ALIGNED : 1.0f;
            const float baseRadius = radiusScale * th * mCurrentFrame.mvScaleFactors[predictedLevel];

            int bestIdx = -1;
            float bestDist2 = 1e10f;

            // 按网格取邻域候选特征点
            static thread_local std::vector<size_t> s_localIndices;
            s_localIndices.clear();
            mCurrentFrame.GetFeaturesInArea(u, v, baseRadius, s_localIndices, predictedLevel-1, predictedLevel+1);

            const vector<size_t>& vIndices = s_localIndices;

            for(size_t i : vIndices)
            {
                if(mCurrentFrame.mvpMapPoints[i]) continue; // 已匹配
                const mcv::KeyPoint &kp = mCurrentFrame.mvKeysUn[i];

                const float du = kp.pt.x - u;
                const float dv = kp.pt.y - v;
                const float dist2 = du*du + dv*dv;

                if(dist2 < bestDist2 && dist2 < baseRadius*baseRadius)
                {
                    bestDist2 = dist2;
                    bestIdx = i;
                }
            }
            if (bestIdx >= 0)
            {
                mCurrentFrame.mvpMapPoints[bestIdx] = pMP;
                pMP->IncreaseVisible();
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                additionalMatches++;
            }
        }

    }
}

void Tracking::UpdateLocalMap()
{
    // 刷新局部关键帧与局部地图点
    UpdateLocalKeyFrames();
    UpdateLocalPoints();
}

void Tracking::UpdateLocalPoints()
{
    mvpLocalMapPoints.clear();

    // 线程局部复用缓冲，减少重复分配
    static thread_local std::vector<MapPoint*> s_vpKFMatches;
    for(vector<KeyFrame*>::const_iterator itKF=mvpLocalKeyFrames.begin(), itEndKF=mvpLocalKeyFrames.end(); itKF!=itEndKF; itKF++)
    {
        KeyFrame* pKF = *itKF;
        s_vpKFMatches.clear();
        pKF->AppendMapPointMatches(s_vpKFMatches);

        for(size_t i=0, n=s_vpKFMatches.size(); i<n; ++i)
        {
            MapPoint* pMP = s_vpKFMatches[i];
            if(!pMP)
                continue;
            if(pMP->mnTrackReferenceForFrame==mCurrentFrame.mnId)
                continue;
            if(!pMP->isBad())
            {
                mvpLocalMapPoints.push_back(pMP);
                pMP->mnTrackReferenceForFrame=mCurrentFrame.mnId;
            }
        }
    }

    if((int)mvpLocalMapPoints.size() > TRACKING_MAX_LOCAL_MAP_POINTS)
    {
        // 1. 快速分区：已加载的地图点 mbFromLoadedMap 优先
        auto pivot = std::partition(mvpLocalMapPoints.begin(), mvpLocalMapPoints.end(),
                                    [](const MapPoint* p) { return p->mbFromLoadedMap; });

        // 2. 判断已加载点数量是否超限
        int numLoaded = std::distance(mvpLocalMapPoints.begin(), pivot);
        if(numLoaded < TRACKING_MAX_LOCAL_MAP_POINTS)
        {
            // 已加载点未占满上限时，压缩普通点数量（按观测数降序）
            // 观测数由建图线程并发修改，先快照再排序，保证比较器满足严格弱序
            static thread_local std::vector<std::pair<int, MapPoint*> > s_vObsSnap;
            s_vObsSnap.clear();
            s_vObsSnap.reserve(mvpLocalMapPoints.end() - pivot);
            for(auto it = pivot; it != mvpLocalMapPoints.end(); ++it)
                s_vObsSnap.push_back(std::make_pair((*it)->Observations(), *it));
            const size_t nth = TRACKING_MAX_LOCAL_MAP_POINTS - numLoaded;
            std::nth_element(s_vObsSnap.begin(), s_vObsSnap.begin() + nth, s_vObsSnap.end(),
                             [](const std::pair<int, MapPoint*>& a, const std::pair<int, MapPoint*>& b) {
                                 return a.first > b.first;
                             });
            for(size_t k = 0; k < s_vObsSnap.size(); ++k)
                *(pivot + k) = s_vObsSnap[k].second;
        }
        mvpLocalMapPoints.resize(TRACKING_MAX_LOCAL_MAP_POINTS);
    }

}

void Tracking::UpdateLocalKeyFrames()
{
    // 每个地图点都会投票给观察到它的关键帧：票数记在关键帧的本帧计数上，首次被投时登记
    const long unsigned int voteStamp = mCurrentFrame.mnId;
    static thread_local std::vector<KeyFrame*> s_vVotedKFs;
    s_vVotedKFs.clear();
    for(int i=0; i<mCurrentFrame.N; i++)
    {
        if(mCurrentFrame.mvpMapPoints[i])
        {
            MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
            if(!pMP->isBad())
            {
                pMP->ForEachObservation([&](KeyFrame* pKF, size_t) {
                    if(pKF->isBad())
                        return;
                    if(pKF->mnTrackVoteFrame != voteStamp)
                    {
                        pKF->mnTrackVoteFrame = voteStamp;
                        pKF->mnTrackVotes = 0;
                        s_vVotedKFs.push_back(pKF);
                    }
                    pKF->mnTrackVotes++;
                });
            }
            else
            {
                mCurrentFrame.mvpMapPoints[i]=nullptr;
            }
        }
    }

    if(s_vVotedKFs.empty())
        return;

    // 按关键帧 id 升序遍历，与按 IdLess 排序的计数表顺序一致（决定平票时的参考关键帧与局部关键帧顺序）
    std::sort(s_vVotedKFs.begin(), s_vVotedKFs.end(), KeyFrame::lId);

    int max=0;
    KeyFrame* pKFmax= nullptr;

    mvpLocalKeyFrames.clear();
    mvpLocalKeyFrames.reserve(3*s_vVotedKFs.size());

    // 所有观察到地图点的关键帧都包含在局部地图中。同时检查哪个关键帧共享最多的点
    for(size_t k=0, kend=s_vVotedKFs.size(); k<kend; k++)
    {
        KeyFrame* pKF = s_vVotedKFs[k];

        if(pKF->isBad())
            continue;

        if(pKF->mnTrackVotes>max)
        {
            max=pKF->mnTrackVotes;
            pKFmax=pKF;
        }

        mvpLocalKeyFrames.push_back(pKF);
        pKF->mnTrackReferenceForFrame = mCurrentFrame.mnId;
    }

    // 还包括一些尚未包含的关键帧，它们是已包含关键帧的邻居
    const size_t nMaxLocalKFs = MAX_LOCAL_KEYFRAMES;
    for(size_t i=0; i<mvpLocalKeyFrames.size(); i++)
    {
        // 限制关键帧数量
        if(mvpLocalKeyFrames.size() > nMaxLocalKFs)
            break;

        KeyFrame* pKF = mvpLocalKeyFrames[i];

        const vector<KeyFrame*> vNeighs = pKF->GetBestCovisibilityKeyFrames(COVISIBILITY_NEIGHBOR_COUNT);

        for(vector<KeyFrame*>::const_iterator itNeighKF=vNeighs.begin(), itEndNeighKF=vNeighs.end(); itNeighKF!=itEndNeighKF; itNeighKF++)
        {
            KeyFrame* pNeighKF = *itNeighKF;
            if(!pNeighKF->isBad())
            {
                if(pNeighKF->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
                {
                    mvpLocalKeyFrames.push_back(pNeighKF);
                    pNeighKF->mnTrackReferenceForFrame=mCurrentFrame.mnId;
                }
            }
        }

        static thread_local std::vector<KeyFrame*> s_vChilds;
        pKF->GetChilds(s_vChilds);
        for(size_t ic = 0, icend = s_vChilds.size(); ic < icend; ++ic)
        {
            KeyFrame* pChildKF = s_vChilds[ic];
            if(!pChildKF->isBad())
            {
                if(pChildKF->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
                {
                    mvpLocalKeyFrames.push_back(pChildKF);
                    pChildKF->mnTrackReferenceForFrame=mCurrentFrame.mnId;
                }
            }
        }

        KeyFrame* pParent = pKF->GetParent();
        if(pParent)
        {
            if(pParent->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
            {
                mvpLocalKeyFrames.push_back(pParent);
                pParent->mnTrackReferenceForFrame=mCurrentFrame.mnId;
            }
        }

    }

    if(pKFmax)
    {
        mpReferenceKF = pKFmax;
        mCurrentFrame.mpReferenceKF = mpReferenceKF;
    }
}

bool Tracking::Relocalization()
{

    // 跟踪丢失：查询关键帧数据库获取重定位候选关键帧
    std::vector<KeyFrame*> vpCandidateKFs;
    {
        VT_PROFILE_SCOPE("Reloc_DetectCandidates");
        vpCandidateKFs = mpKeyFrameDB->DetectRelocalizationCandidates(&mCurrentFrame);
    }

    bool bMatch = false;
    KeyFrame* pMatchedKF = nullptr;

    if(!vpCandidateKFs.empty())
    {
        int nKFs = vpCandidateKFs.size();

        // 先对每个候选帧做 ORB 匹配
        // 匹配数足够时初始化 PnP 求解器
        ORBmatcher matcher(ORB_MATCHER_NNRATIO_RELOC,true);

        vector<PnPsolver*> vpPnPsolvers;
        vpPnPsolvers.resize(nKFs);

        vector<vector<MapPoint*> > vvpMapPointMatches;
        vvpMapPointMatches.resize(nKFs);

        vector<int> vbDiscarded;
        vbDiscarded.resize(nKFs, 0);

        int nCandidates=0;

        // 限制最大候选数量，防止计算量过大导致卡死
        const int MAX_RELOC_CANDIDATES = RELOC_MAX_CANDIDATE_KFS;
        if(nKFs > MAX_RELOC_CANDIDATES) {
            // 简单截断，仅保留前 N 个候选
            nKFs = MAX_RELOC_CANDIDATES;
            vpCandidateKFs.resize(MAX_RELOC_CANDIDATES);
            vpPnPsolvers.resize(MAX_RELOC_CANDIDATES);
            vvpMapPointMatches.resize(MAX_RELOC_CANDIDATES);
            vbDiscarded.resize(MAX_RELOC_CANDIDATES);
        }

    for(int i=0; i<nKFs; i++)
    {
        VT_PROFILE_SCOPE("Reloc_SearchByHBST");
        try {
            KeyFrame* pKF = vpCandidateKFs[i];
            if(!pKF || pKF->isBad())
            {
                vbDiscarded[i] = true;
            }
            else
            {
                int nmatches = matcher.SearchByHBST(pKF,mCurrentFrame,vvpMapPointMatches[i]);
                if(nmatches<TRACKING_REFKF_MIN_MATCHES)
                {
                    vbDiscarded[i] = true;
                }
                else
                {
                    PnPsolver* pSolver = new PnPsolver(mCurrentFrame,vvpMapPointMatches[i]);
                    pSolver->SetRansacParameters(PNP_RANSAC_PROB, PNP_RANSAC_MIN_INLIERS, PNP_RANSAC_MAX_ITERS, PNP_RANSAC_MIN_SET, PNP_RANSAC_EPSILON, PNP_RANSAC_TH2);
                    vpPnPsolvers[i] = pSolver;
                }
            }
        } catch (...) {
            vbDiscarded[i] = true;
        }
    }

    // 统计有效候选数
    for(int i=0; i<nKFs; i++) {
        if(!vbDiscarded[i]) nCandidates++;
    }

    // 用 PnP RANSAC 求解候选位姿，各候选迭代次数有界
    ORBmatcher matcher2(ORB_MATCHER_NNRATIO_MOTION,true);

    {
        VT_PROFILE_SCOPE("Reloc_PnP_RANSAC");
        while(nCandidates>0 && !bMatch)
        {
            for(int i=0; i<nKFs; i++)
        {
            if(vbDiscarded[i])
                continue;

            // 执行Ransac迭代
            vector<bool> vbInliers;
            int nInliers;
            bool bNoMore;

            PnPsolver* pSolver = vpPnPsolvers[i];

            // 防止空指针解引用
            if(!pSolver) {
                vbDiscarded[i] = true;
                nCandidates--;
                continue;
            }

            mcv::Mat Tcw = pSolver->iterate(RELOC_RANSAC_ROUND_ITERS,bNoMore,vbInliers,nInliers);

            // 如果Ransac达到最大迭代次数，则丢弃关键帧
            if(bNoMore)
            {
                vbDiscarded[i]=true;
                nCandidates--;
            }

            // 如果计算出相机姿态，则进行优化
            if(!Tcw.empty())
            {
                Tcw.copyTo(mCurrentFrame.mTcw);

                MapPointSet sFound;

                const int np = vbInliers.size();

                for(int j=0; j<np; j++)
                {
                    if(vbInliers[j])
                    {
                        mCurrentFrame.mvpMapPoints[j]=vvpMapPointMatches[i][j];
                        sFound.insert(vvpMapPointMatches[i][j]);
                    }
                    else
                        mCurrentFrame.mvpMapPoints[j]=nullptr;
                }

                int nGood;
                {
                    VT_PROFILE_SCOPE("Reloc_PoseOpt");
                    nGood = Optimizer::PoseOptimization(&mCurrentFrame);
                }

                if(nGood<TRACKING_POSE_OPT_MIN_INLIERS)
                    continue;

                for(int io =0; io<mCurrentFrame.N; io++)
                    if(mCurrentFrame.mvbOutlier[io])
                        mCurrentFrame.mvpMapPoints[io]=nullptr;

                // 如果内点较少，在粗窗口中通过投影搜索并再次优化
                if(nGood<RELOC_SUCCESS_INLIERS)
                {
                    int nadditional =matcher2.SearchByProjection(mCurrentFrame,vpCandidateKFs[i],sFound,RELOC_PROJ_TH_COARSE,RELOC_PROJ_MAX_COARSE);

                    if(nadditional+nGood>=RELOC_SUCCESS_INLIERS)
                    {
                        nGood = Optimizer::PoseOptimization(&mCurrentFrame);

                        // 如果内点较多但仍不够，在更窄的窗口中再次通过投影搜索
                        if(nGood>RELOC_NARROW_TRIGGER_INLIERS && nGood<RELOC_SUCCESS_INLIERS)
                        {
                            sFound.clear();
                            for(int ip =0; ip<mCurrentFrame.N; ip++)
                                if(mCurrentFrame.mvpMapPoints[ip])
                                    sFound.insert(mCurrentFrame.mvpMapPoints[ip]);
                            nadditional =matcher2.SearchByProjection(mCurrentFrame,vpCandidateKFs[i],sFound,RELOC_PROJ_TH_NARROW,RELOC_PROJ_MAX_NARROW);

                            if(nGood+nadditional>=RELOC_SUCCESS_INLIERS)
                            {
                                nGood = Optimizer::PoseOptimization(&mCurrentFrame);

                                for(int io =0; io<mCurrentFrame.N; io++)
                                    if(mCurrentFrame.mvbOutlier[io])
                                        mCurrentFrame.mvpMapPoints[io]=nullptr;
                            }
                        }
                    }
                }

                // 如果姿态由足够的内点支持，则停止ransac并继续
                if(nGood>=RELOC_SUCCESS_INLIERS)
                {
                    bMatch = true;
                    pMatchedKF = vpCandidateKFs[i];
                    break;
                }
            }
        }
    }
    }

    // 清理 PnP 求解器
    for(int i=0; i<nKFs; i++)
    {
        if(vpPnPsolvers[i])
            delete vpPnPsolvers[i];
    }
    } // end if(!vpCandidateKFs.empty())

    if(!bMatch)
    {
        // 尝试使用已加载/扫描的参考缓存进行降级重定位
        bool loadedRefs;
        // 检查缓存树是否可用
        std::shared_ptr<HBSTTree> pTree;
        mcv::Mat refDesc;
        std::shared_ptr<const std::vector<MapPoint*>> refMPs;
        std::shared_ptr<const std::vector<RefMPSnapshot>> refSnaps;

        {
            std::unique_lock<std::mutex> lk(mMutexReloc);
            pTree = mpRefTree;
            refDesc = mRefDesc;
            refMPs = mpRefIdxToMP;
            refSnaps = mpRefSnapshots;
            loadedRefs = mRefHasLoaded;
        }

        // 连续丢失时降频执行 HBST 兜底匹配
        const bool bRunFallback = (mConsecutiveLostFrames <= 2) || ((mCurrentFrame.mnId % 4) == 0);
        if (bRunFallback && pTree && !mCurrentFrame.mDescriptors.empty() && refDesc.rows > 0 && refSnaps && refDesc.rows == (int)refSnaps->size()) {
            VT_PROFILE_SCOPE("Reloc_Fallback");
            // 复用本帧缓存的 HBST 树（DetectRelocalizationCandidates 已构建）；
            // matchables 由树持有，不可 delete
            std::shared_ptr<HBSTTree> treeFrame = mCurrentFrame.GetHBSTTree();
            if(!treeFrame)
                return false; // 不可达：上方已保证 mCurrentFrame.mDescriptors 非空

            HBSTTree::MatchVector treeMatches;
            pTree->match(treeFrame->matchables(), treeMatches, HBST_MATCH_MAX_DIST);

            if(treeMatches.size() >= HBST_RELOC_MIN_MATCHES) {
                // 收集2D-3D点对应关系
                std::vector<mcv::Point2f> pts2d; pts2d.reserve(treeMatches.size());
                std::vector<mcv::Point3f> pts3d; pts3d.reserve(treeMatches.size());
                std::vector<int> qIdx; qIdx.reserve(treeMatches.size());
                std::vector<int> refIdx; refIdx.reserve(treeMatches.size());
                std::vector<int> descDist; descDist.reserve(treeMatches.size());

                for(const auto& m : treeMatches) {
                    int idx2D = m.object_query;
                    int idxRef = m.object_references.empty() ? -1 : (int)m.object_references[0];
                    if(idx2D >= 0 && idx2D < mCurrentFrame.N && idxRef >= 0 && idxRef < (int)refSnaps->size()) {
                        pts2d.push_back(mCurrentFrame.mvKeysUn[idx2D].pt);
                        const auto& snap = (*refSnaps)[idxRef];
                        pts3d.emplace_back(snap.Pw.x, snap.Pw.y, snap.Pw.z);
                        qIdx.push_back(idx2D);
                        refIdx.push_back(idxRef);
                        descDist.push_back(m.distance);
                    }
                }

                // 过滤输入并求解PnP
                if(pts3d.size() >= PNP_MIN_SAMPLES_RANSAC) {
                    std::vector<mcv::Point3f> f3d; std::vector<mcv::Point2f> f2d;
                    std::vector<int> fq, fr;
                    FilterPnPInputsSync(pts3d, pts2d, qIdx, refIdx, f3d, f2d, fq, fr);

                    if(f3d.size() >= PNP_MIN_SAMPLES_RANSAC) {
                        mcv::Mat K = mCurrentFrame.mK;
                        mcv::Mat R, tvec;
                        std::vector<int> inliers;
                        int solvedMap = -1;
                        bool ok = SolveMapPnP(f3d, f2d, fr, *refSnaps, K, R, tvec, inliers, solvedMap);

                        if(ok && inliers.size() >= RELOC_MIN_INLIERS_FOR_ALIGN) {
                            // 只有尚未建立局部坐标系时，才能直接以加载地图作为世界系。
                            mcv::Mat alignment;
                            float scale = 1.f;
                            if (loadedRefs) {
                                const bool hasLocal = mpReferenceKF || mpMap->KeyFramesInMap() != 0 ||
                                    mpMap->MapPointsInMap() > mpMap->GetLoadedMapMPCount();
                                std::unique_lock<std::mutex> lk(mMutexReloc);
                                if (mbHaveMapAlign && mnCurrentMapId.load() == solvedMap) {
                                    if (mT_slam_from_map.empty()) return false;
                                    alignment = mT_slam_from_map.clone();
                                    scale = mAlignScale;
                                } else if (hasLocal) {
                                    // 单帧 PnP 无法恢复两张独立单目地图之间的尺度。
                                    return false;
                                }
                            }
                            mcv::Mat Tcw = mcv::Mat::eye(4,4,MCV_32F);
                            R.copyTo(Tcw.rowRange(0,3).colRange(0,3));
                            tvec.copyTo(Tcw.rowRange(0,3).col(3));

                            mCurrentFrame.SetPose(Tcw);

                            // 初始化地图点匹配为空
                            mCurrentFrame.mvpMapPoints = std::vector<MapPoint*>(mCurrentFrame.N, nullptr);

                            // 为内点设置匹配
                            for(int idx : inliers) {
                                if(idx >= 0 && idx < (int)fq.size()) {
                                    int q = fq[idx];
                                    int r = fr[idx];
                                    if(q >= 0 && q < mCurrentFrame.N && r >= 0 && refMPs && r < (int)refMPs->size()) {
                                        MapPoint* pMP = (*refMPs)[r];
                                        if(pMP && !pMP->isBad()) {
                                            mCurrentFrame.mvpMapPoints[q] = pMP;
                                        }
                                    }
                                }
                            }

                            // 显式重置mvbOutlier为false，以便PoseOptimization可以优化所有匹配
                            mCurrentFrame.mvbOutlier = std::vector<bool>(mCurrentFrame.N, false);

                            // PnP 解算位于加载点坐标系，允许加载点参与位姿优化。
                            int nGood = Optimizer::PoseOptimization(&mCurrentFrame, loadedRefs);

                            if(nGood >= TRACKING_POSE_OPT_MIN_INLIERS) {
                                for(int io=0; io<mCurrentFrame.N; io++) {
                                    if(mCurrentFrame.mvbOutlier[io]) {
                                        mCurrentFrame.mvpMapPoints[io] = nullptr;
                                    }
                                }

                                if (!alignment.empty()) {
                                    mcv::Mat local = LocalPoseFromMap(mCurrentFrame.mTcw, alignment, scale);
                                    if (local.empty()) return false;
                                    mCurrentFrame.SetPose(local);
                                } else if (loadedRefs) {
                                    std::unique_lock<std::mutex> lk(mMutexReloc);
                                    if (solvedMap >= 0) mnCurrentMapId = solvedMap;
                                    mbHaveMapAlign = true;
                                    mT_slam_from_map = mcv::Mat::eye(4, 4, MCV_32F);
                                    mSmoothedT_slam_from_map = mcv::Mat::eye(4, 4, MCV_32F);
                                    mAlignScale = 1.0f;
                                    mAlignConfidence = RELOC_FALLBACK_CONFIDENCE;
                                    mLastAlignTs = mLastTimestamp;
                                    mAlignUpdateCount++;
                                }

                                LOGD("基于缓存的降级重定位成功！内点数 = %d, 优化后内点数 = %d", (int)inliers.size(), nGood);
                                mnLastRelocFrameId = mCurrentFrame.mnId;
                                return true;
                            }
                        }
                    }
                }
            }
        }
        return false;
    }
    else
    {
        mnLastRelocFrameId = mCurrentFrame.mnId;
        ClearMapAlignment();
        if(pMatchedKF)
        {
            mpReferenceKF = pMatchedKF;
            mCurrentFrame.mpReferenceKF = pMatchedKF;
            Map* pTargetMap = pMatchedKF->GetMap();
            if(pTargetMap && pTargetMap != mpMap)
            {
                LOGD("重定位成功并切换子地图: ID %lu -> %lu", mpMap ? mpMap->mnId : 0, pTargetMap->mnId);
                mLastFrame = Frame();
                mVelocity = mcv::Mat();
                if(mpSystem)
                {
                    mpSystem->SwitchToMap(pTargetMap);
                }
                else
                {
                    SetMap(pTargetMap);
                    mnCurrentMapId = (int)pTargetMap->mnId;
                }
            }
            else if(pTargetMap)
            {
                // 同一子地图内重定位不改变地图标识：直接赋 Map::mnId 会与加载点 id 不一致，当前地图 id 交由对齐结果维护
            }
        }
        return true;
    }

}

void Tracking::Reset()
{
    LOGD("跟踪::重置 地图=%p", (void*)mpMap);

    StopGlobalRelocThread();
    // 建图线程是回环队列的生产者，先确认它不会再投递旧帧。
    mpLocalMapper->RequestReset();
    mpLocalMapper->WaitForResetComplete();
    mpLoopClosing->RequestReset();
    mpLoopClosing->WaitForResetComplete();
    mpKeyFrameDB->clear();
    if (mpSystem) mpSystem->PruneLoadedPoints();

    // 完全清空重定位缓存和对齐状态，确保Reset后不会残留旧状态
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        // 清空参考缓存
        mRefDesc.release();
        mpRefIdxToMP.reset();
        mpRefSnapshots.reset();
        mpRefTree.reset();
        mRefHasLoaded = false;
        mRefGrid.Clear();
        mRefCachedMPCount = 0;
        mRefLastBuildTs = 0.0;
        mRefLastBuildMPCount = 0;
        mRefLastBuildKFCount = 0;

        // 清空对齐状态（确保在清空缓存后清除）
        mbHaveMapAlign = false;
        mAlignConfidence = 0.0f;
        mLastAlignTs = 0.0;
        mT_slam_from_map.release();
        mSmoothedT_slam_from_map.release();
        mAlignScale = 1.0f;
        mAlignUpdateCount = 0;

        mPendingMapId = -1;
        mPendingMapCount = 0;
        mNoCurMapLoadedInliersFrames = 0;
        mLastAcceptedAlignInliers = 0;

        // 重置快照序列号，确保后台线程不会使用旧快照
        mSnapSeqProduced.store(0ULL);
        mSnapSeqConsumed.store(0ULL);

        // 清空最后快照数据
        mLastDesc.release();
        mLastKeysUn.clear();
        mLastSlamDepth.clear();
        mLastN = 0;
        mLastTimestamp = 0.0;
        mLastTcwSlam.release();
    }

    // 清空重定位缓冲区，确保不会使用旧的对齐结果
    {
        std::unique_lock<std::mutex> lk(mMutexRelocBuf);
        mRelocBuf.T_slam_from_map.release();
        mRelocBuf.inliers = 0;
        mRelocBuf.confidence = 0.0f;
        mRelocBuf.ts = 0.0;
        mRelocSeqProduced = 0ULL;
        mRelocSeqConsumed = 0ULL;
    }

    // 重置匹配分数
    mRelocMatchScore.store(0.0f);
    // Reset 后进入冷却期，待新扫描点积累后再重定位
    mRelocCooldownFrames = RESET_COOLDOWN_FRAMES;
    mConsecutiveFail = 0;
    mnMatchesInliers = mnLocalMatchesInliers = mnLoadedMapInliers = 0;

    // 清除地图前，先将已加载的地图点从地图中移出（仅移出，不 delete）
    std::vector<MapPoint*> savedLoadedMPs;
    {
        std::vector<MapPoint*> allMPs = mpMap->GetAllMapPoints();
        int total = (int)allMPs.size();
        for(MapPoint* p : allMPs) {
            if(p && !p->isBad() && p->mbFromLoadedMap) {
                savedLoadedMPs.push_back(p);
                mpMap->EraseMapPoint(p, false); // 只从集合移除，不 delete
            }
        }
        LOGD("跟踪::清理地图 总点数=%d 已移出已加载点=%d 将被清理的扫描点=%d",
             total, (int)savedLoadedMPs.size(), total - (int)savedLoadedMPs.size());
    }

    // 清除地图（此时只会删除扫描建立的普通点和关键帧，已加载点已安全移出）
    mpMap->clear();

    // 重新将已加载地图点加回地图，使其在新的跟踪周期中继续可用于匹配
    for(MapPoint* p : savedLoadedMPs) {
        mpMap->AddMapPoint(p);
    }
    if(!savedLoadedMPs.empty()) {
        LOGD("跟踪::重置: 已将 %d 个已加载地图点重新加回地图", (int)savedLoadedMPs.size());
    }

    // 重置跟踪状态时保留帧和关键帧的全局编号。
    mState = NO_IMAGES_YET;
    mpReferenceKF = nullptr;
    mLastFrame = Frame();
    mCurrentFrame = Frame();

    mpInitializer.reset();
    mpInitializerBackup.reset();
    mbBackupPending = false;
    mLastInitAttemptTime = 0.0;

    // 启动后台重定位线程，使缓存构建标志生效
    StartGlobalRelocThread();
    LOGD("跟踪::重置结束");

    mlRelativeFramePoses.clear();
    mlpReferences.clear();
    mlFrameTimes.clear();
    mlbLost.clear();

    // 若恢复了已加载地图点，在后台线程启动后重建重定位缓存，必须在 StartGlobalRelocThread 后（mbRelocThreadStop 已重置为 false）
    if(!savedLoadedMPs.empty()) {
        ClearMapAlignment();
        // 有已加载地图时无需等待冷却，重置后立即可基于已加载点重定位
        mRelocCooldownFrames = 0;
        // 由后台重定位线程异步重建
        InvalidateRefCache();
        LOGD("跟踪::重置: 已标记重建已加载地图缓存（%d 个点），冷却取消，重置后立即可重定位",
             (int)savedLoadedMPs.size());
    }
}

void Tracking::ClearTrackingState()
{
    LOGD("跟踪::清除状态 (仅运行时)");

    // 清除跟踪状态但保留加载地图点：只有真正具备已对齐的加载地图时，才设LOST尝试重定位
    if(mbHaveMapAlign && mpMap && mpMap->KeyFramesInMap() > 0) {
        mState = LOST;
    } else {
        mState = NO_IMAGES_YET;
    }
    mnLastRelocFrameId = 0;
    mlRelativeFramePoses.clear();
    mlpReferences.clear();
    mlFrameTimes.clear();
    mlbLost.clear();
    mpReferenceKF = nullptr;
    mLastFrame = Frame();
    mCurrentFrame = Frame();

    mpInitializer.reset();
    mpInitializerBackup.reset();
    mbBackupPending = false;

    // 清除关键帧引用以防止访问已删除的对象
    mpLastKeyFrame = nullptr;
    mpReferenceKF = nullptr;

    // 清除本地跟踪向量
    mvpLocalKeyFrames.clear();
    mvpLocalMapPoints.clear();

    // 清除对齐状态和重定位缓冲区，确保不会使用旧的对齐结果，如果地图点还在，需要立即重建重定位缓存以确保一致性
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        // 清除对齐状态
        mbHaveMapAlign = false;
        mAlignConfidence = 0.0f;
        mLastAlignTs = 0.0;
        mT_slam_from_map.release();
        mSmoothedT_slam_from_map.release();
        mAlignScale = 1.0f;
        mAlignUpdateCount = 0;

        mPendingMapId = -1;
        mPendingMapCount = 0;
        mNoCurMapLoadedInliersFrames = 0;
        mLastAcceptedAlignInliers = 0;

        // 重置快照序列号
        mSnapSeqProduced.store(0ULL);
        mSnapSeqConsumed.store(0ULL);

        // 清空最后快照数据
        mLastDesc.release();
        mLastKeysUn.clear();
        mLastSlamDepth.clear();
        mLastN = 0;
        mLastTimestamp = 0.0;
        mLastTcwSlam.release();

        // 清空重定位缓存并强制重建；Reset 后地图点对象可能已变化，旧缓存失效
        mRefDesc.release();
        mpRefIdxToMP.reset();
        mpRefSnapshots.reset();
        mpRefTree.reset();
        mRefHasLoaded = false;
        mRefGrid.Clear();
        mRefCachedMPCount = 0;
        mRefLastBuildTs = 0.0;
        mRefLastBuildMPCount = 0;
        mRefLastBuildKFCount = 0;
    }

    // 如果地图点还在，标记重建重定位缓存
    if(mpMap && mpMap->MapPointsInMap() > 0) {
        LOGD("清除跟踪状态: 标记重建缓存");
        InvalidateRefCache();
    }

    // 清空重定位缓冲区
    {
        std::unique_lock<std::mutex> lk(mMutexRelocBuf);
        mRelocBuf.T_slam_from_map.release();
        mRelocBuf.inliers = 0;
        mRelocBuf.confidence = 0.0f;
        mRelocBuf.ts = 0.0;
        mRelocSeqProduced = 0ULL;
        mRelocSeqConsumed = 0ULL;
    }

    // 重置匹配分数和冷却期
    mRelocMatchScore.store(0.0f);
    mRelocCooldownFrames = 0;
    mConsecutiveFail = 0;
    mnMatchesInliers = mnLocalMatchesInliers = mnLoadedMapInliers = 0;

    LOGD("跟踪::清除跟踪状态: 运行时状态已清除，地图点已保留");
}

void Tracking::PrepareForNewMap()
{
    // 仅清除运行时状态，不调用RequestReset/mpMap->clear/StopGlobalRelocThread
    LOGD("跟踪::PrepareForNewMap (轻量切图，仅清运行时状态)");

    mState = NO_IMAGES_YET;
    mpLastKeyFrame = nullptr;
    mpReferenceKF = nullptr;
    mvpLocalKeyFrames.clear();
    mvpLocalMapPoints.clear();
    mlRelativeFramePoses.clear();
    mlpReferences.clear();
    mlFrameTimes.clear();
    mlbLost.clear();
    mConsecutiveLostFrames = 0;
    mConsecutiveFail = 0;
    mnMatchesInliers = mnLocalMatchesInliers = mnLoadedMapInliers = 0;
    mnLastRelocFrameId = 0;
    mLastInitAttemptTime = 0.0;
    mlpTemporalPoints.clear();
    mVelocity = mcv::Mat();

    mpInitializer.reset();
    mpInitializerBackup.reset();
    mbBackupPending = false;

    mTrackingOK.store(false);
    mLastTrackingInliers.store(0);
    mRelocMatchScore.store(0.0f);
    mRelocCooldownFrames = RESET_COOLDOWN_FRAMES; // 重置冷却帧数
    mRefCacheRetryCount = 0;
}

void Tracking::ClearRelocCacheForMapSwitch()
{
    // 仅清空加载/旧地图的重定位缓存与对齐状态（不释放Map或停后台线程）
    // 切换顺序：停后台线程与清缓存，SwitchToMap，最后 PrepareForNewMap 并重启线程
    LOGD("跟踪::ClearRelocCacheForMapSwitch (仅清重定位缓存)");

    {
        std::unique_lock<std::mutex> lk(mMutexReloc);

        mRefDesc.release();
        mpRefIdxToMP.reset();
        mpRefSnapshots.reset();
        mpRefTree.reset();
        mRefHasLoaded = false;
        mRefGrid.Clear();
        mRefCachedMPCount = 0;
        mRefLastBuildTs = 0.0;
        mRefLastBuildMPCount = 0;
        mRefLastBuildKFCount = 0;

        mLastDesc.release();
        mLastKeysUn.clear();
        mLastSlamDepth.clear();
        mLastN = 0;
        mLastTimestamp = 0.0;
        mLastTcwSlam.release();
        mSnapSeqProduced.store(0ULL);
        mSnapSeqConsumed.store(0ULL);

        mbHaveMapAlign = false;
        mAlignConfidence = 0.0f;
        mLastAlignTs = 0.0;
        mT_slam_from_map.release();
        mSmoothedT_slam_from_map.release();
        mAlignScale = 1.0f;
        mAlignUpdateCount = 0;

        mPendingMapId = -1;
        mPendingMapCount = 0;
        mNoCurMapLoadedInliersFrames = 0;
        mLastAcceptedAlignInliers = 0;
    }

    {
        std::unique_lock<std::mutex> lk(mMutexRelocBuf);
        mRelocBuf.T_slam_from_map.release();
        mRelocBuf.inliers = 0;
        mRelocBuf.confidence = 0.0f;
        mRelocBuf.ts = 0.0;
        mRelocSeqProduced = 0ULL;
        mRelocSeqConsumed = 0ULL;
    }

    mPendingMapId = -1;
    mPendingMapCount = 0;
    mPendingAlign = RelocAlignResult();
    mLastAcceptedAlignInliers = 0;
}

void Tracking::ClearRelocCache()
{
    LOGD("跟踪::清除重定位缓存: 仅清除重定位相关缓存，保持跟踪状态");

    // 清除对齐状态和重定位缓冲区
    {
        std::unique_lock<std::mutex> lk(mMutexReloc);
        // 清除对齐状态
        mbHaveMapAlign = false;
        mAlignConfidence = 0.0f;
        mLastAlignTs = 0.0;
        mT_slam_from_map.release();
        mSmoothedT_slam_from_map.release();
        mAlignScale = 1.0f;
        mAlignUpdateCount = 0;

        mPendingMapId = -1;
        mPendingMapCount = 0;
        mNoCurMapLoadedInliersFrames = 0;
        mLastAcceptedAlignInliers = 0;

        // 清空旧的重定位缓存
        mRefDesc.release();
        mpRefIdxToMP.reset();
        mpRefSnapshots.reset();
        mpRefTree.reset();
        mRefHasLoaded = false;
        mRefGrid.Clear();
        mRefCachedMPCount = 0;
        mRefLastBuildTs = 0.0;
        mRefLastBuildMPCount = 0;
        mRefLastBuildKFCount = 0;
    }

    // 清空重定位缓冲区
    {
        std::unique_lock<std::mutex> lk(mMutexRelocBuf);
        mRelocBuf.T_slam_from_map.release();
        mRelocBuf.inliers = 0;
        mRelocBuf.confidence = 0.0f;
        mRelocBuf.ts = 0.0;
        mRelocSeqProduced = 0ULL;
        mRelocSeqConsumed = 0ULL;
    }

    // 重置匹配分数和冷却期
    mRelocMatchScore.store(0.0f);
    mRelocCooldownFrames = 0;
    mConsecutiveFail = 0;

    LOGD("跟踪::清除重定位缓存: 完成");
}

void Tracking::UpdateCalibration(float fx, float fy, float cx, float cy)
{
    std::unique_lock<std::mutex> lock(mMutexReloc);
    mK.at<float>(0,0) = fx;
    mK.at<float>(1,1) = fy;
    mK.at<float>(0,2) = cx;
    mK.at<float>(1,2) = cy;

    // 如果当前帧已实例化，更新其持有的内参K的副本
    if(!mCurrentFrame.mK.empty()) {
        mCurrentFrame.mK.at<float>(0,0) = fx;
        mCurrentFrame.mK.at<float>(1,1) = fy;
        mCurrentFrame.mK.at<float>(0,2) = cx;
        mCurrentFrame.mK.at<float>(1,2) = cy;
    }

    // 将静态初始计算标志设为true，强制下一帧的构造函数重新计算invfx, invfy, cx, cy以及网格宽高
    Frame::mbInitialComputations = true;
}

void Tracking::InformOnlyTracking(const bool &flag)
{
    mbOnlyTracking = flag;
}

void Tracking::LoadedMapGrid::Build(const std::vector<RefMPSnapshot>& snaps, float size)
{
    if (snaps.empty() || !(size > 0.f) || !std::isfinite(size)) return;
    if(snaps.empty()) return;

    cellSize = size;

    // 1. 计算边界
    minX = maxX = snaps[0].Pw.x;
    minY = maxY = snaps[0].Pw.y;
    minZ = maxZ = snaps[0].Pw.z;

    for(const auto& s : snaps) {
        if (!std::isfinite(s.Pw.x) || !std::isfinite(s.Pw.y) || !std::isfinite(s.Pw.z)) return;
        if(s.Pw.x < minX) minX = s.Pw.x;
        if(s.Pw.x > maxX) maxX = s.Pw.x;
        if(s.Pw.y < minY) minY = s.Pw.y;
        if(s.Pw.y > maxY) maxY = s.Pw.y;
        if(s.Pw.z < minZ) minZ = s.Pw.z;
        if(s.Pw.z > maxZ) maxZ = s.Pw.z;
    }

    // 外扩一格以包含边界点
    minX -= cellSize; maxX += cellSize;
    minY -= cellSize; maxY += cellSize;
    minZ -= cellSize; maxZ += cellSize;

    // 网格超出容量时保持 nCols=0 的全搜索回退。
    // 逐轴校验剩余容量后再转 int，确保不溢出。
    long long budget = GRID_CELLS_HARD_CAP;
    auto dimension = [&](float extent) {
        const float cells = extent / cellSize;
        if (!(cells >= 0.f && cells < budget)) return 0;
        const int dim = int(cells)+1;
        budget /= dim;
        return dim;
    };
    const int cols=dimension(maxX-minX);
    const int rows=dimension(maxY-minY);
    const int slices=dimension(maxZ-minZ);
    if (!cols || !rows || !slices) return;
    nCols=cols; nRows=rows; nSlices=slices;

    cells.resize(nCols * nRows * nSlices);

    // 2. 填充网格
    for(size_t i=0; i<snaps.size(); ++i) {
        const auto& s = snaps[i];
        int c = (int)((s.Pw.x - minX) / cellSize);
        int r = (int)((s.Pw.y - minY) / cellSize);
        int sl = (int)((s.Pw.z - minZ) / cellSize);

        if(c>=0 && c<nCols && r>=0 && r<nRows && sl>=0 && sl<nSlices) {
            int idx = sl * (nCols * nRows) + r * nCols + c;
            cells[idx].push_back((int)i);
        }
    }
}

void Tracking::LoadedMapGrid::GetCandidatesInBBox(const mcv::Point3f& center, float radius, std::vector<int>& outIndices) const
{
    if (cells.empty() || !(radius >= 0) || !std::isfinite(radius) ||
        !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z)) return;
    auto cell = [&](float coord, float low, int count) {
        return int(std::max(-1.f, std::min(float(count), (coord-low)/cellSize)));
    };
    const int cMin = std::max(0,cell(center.x-radius,minX,nCols));
    const int cMax = std::min(nCols-1,cell(center.x+radius,minX,nCols));
    const int rMin = std::max(0,cell(center.y-radius,minY,nRows));
    const int rMax = std::min(nRows-1,cell(center.y+radius,minY,nRows));
    const int sMin = std::max(0,cell(center.z-radius,minZ,nSlices));
    const int sMax = std::min(nSlices-1,cell(center.z+radius,minZ,nSlices));
    if (cMin>cMax || rMin>rMax || sMin>sMax) return;

    for(int sl = sMin; sl <= sMax; ++sl) {
        for(int r = rMin; r <= rMax; ++r) {
            for(int c = cMin; c <= cMax; ++c) {
                int idx = sl * (nCols * nRows) + r * nCols + c;
                const auto& cellPoints = cells[idx];
                outIndices.insert(outIndices.end(), cellPoints.begin(), cellPoints.end());
            }
        }
    }
}

void Tracking::LoadedMapGrid::GetCandidatesInSphere(const mcv::Point3f& center, float radius,
                                                    const std::vector<RefMPSnapshot>& snaps,
                                                    std::vector<int>& outIndices) const
{
    if (cells.empty() || !(radius >= 0) || !std::isfinite(radius) ||
        !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z)) return;
    auto cell = [&](float coord, float low, int count) {
        return int(std::max(-1.f, std::min(float(count), (coord-low)/cellSize)));
    };
    const int cMin = std::max(0,cell(center.x-radius,minX,nCols));
    const int cMax = std::min(nCols-1,cell(center.x+radius,minX,nCols));
    const int rMin = std::max(0,cell(center.y-radius,minY,nRows));
    const int rMax = std::min(nRows-1,cell(center.y+radius,minY,nRows));
    const int sMin = std::max(0,cell(center.z-radius,minZ,nSlices));
    const int sMax = std::min(nSlices-1,cell(center.z+radius,minZ,nSlices));
    if (cMin>cMax || rMin>rMax || sMin>sMax) return;

    // 精确球形过滤：剔除包围盒内的冗余候选，预计算平方半径
    const float radiusSq = radius * radius;

    for(int sl = sMin; sl <= sMax; ++sl) {
        for(int r = rMin; r <= rMax; ++r) {
            for(int c = cMin; c <= cMax; ++c) {
                int idx = sl * (nCols * nRows) + r * nCols + c;
                const auto& cellPoints = cells[idx];

                // 对网格内每个点进行精确距离判断
                for(int ptIdx : cellPoints) {
                    if(ptIdx >= 0 && ptIdx < (int)snaps.size()) {
                        const mcv::Point3f& pt = snaps[ptIdx].Pw;

                        const float dx = pt.x - center.x;
                        const float dy = pt.y - center.y;
                        const float dz = pt.z - center.z;
                        const float distSq = dx*dx + dy*dy + dz*dz;

                        if(distSq <= radiusSq) {
                            outIndices.push_back(ptIdx);
                        }
                    }
                }
            }
        }
    }
}

} // namespace ORB_SLAM2
