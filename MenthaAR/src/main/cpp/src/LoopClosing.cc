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
#include "LoopClosing.h"
#include "Sim3Solver.h"
#include "Converter.h"
#include "Optimizer.h"
#include "ORBmatcher.h"
#include <mutex>
#include <thread>
#include <chrono>
#include <cstring>

namespace {
// RAII：发出一份停止请求并等待建图线程停下；release()/析构只撤销自己这一份请求（停止请求按计数配对）
class LocalMappingStopScope {
public:
    LocalMappingStopScope(ORB_SLAM2::LocalMapping* pLM, int timeoutMs) : mpLM(pLM), mbRequested(false), mbActive(false) {
        if(mpLM) {
            mpLM->RequestStop();
            mbRequested = true;
            mbActive = mpLM->WaitForStopped(timeoutMs);
        }
    }
    ~LocalMappingStopScope() {
        release();
    }
    bool isStopped() const { return mbActive; }
    void release() {
        if(mpLM && mbRequested) {
            mpLM->Release();
            mbRequested = false;
            mbActive = false;
        }
    }
private:
    ORB_SLAM2::LocalMapping* mpLM;
    bool mbRequested;
    bool mbActive;
};
}

namespace ORB_SLAM2
{

LoopClosing::LoopClosing(Map *pMap, KeyFrameDatabase *pDB):
    mbResetRequested(false), mbFinishRequested(false), mbFinished(true), mpMap(pMap),
    mpKeyFrameDB(pDB), mpMatchedKF(nullptr), mLastLoopKFid(0), mbRunningGBA(false), mbFinishedGBA(true),
    mbStopGBA(false), mpThreadGBA(nullptr), mnFullBAIdx(0)
{
    mnCovisibilityConsistencyTh = LOOP_COVISIBILITY_CONSISTENCY_TH;
}

void LoopClosing::SetTracker(Tracking *pTracker)
{
    mpTracker=pTracker;
}

void LoopClosing::SetLocalMapper(LocalMapping *pLocalMapper)
{
    mpLocalMapper=pLocalMapper;
}

void LoopClosing::SetMap(Map* pMap)
{
    mpMap = pMap;
}

bool LoopClosing::HasPendingEvent()
{
    {
        unique_lock<mutex> lk(mMutexLoopQueue);
        if(!mlpLoopKeyFrameQueue.empty()) return true;
    }
    return mbFinishRequested.load(std::memory_order_acquire) ||
           mbResetRequested.load(std::memory_order_acquire);
}

void LoopClosing::NotifyEvent()
{
    std::unique_lock<std::mutex> evLock(mMutexEvent);
    mCvEvent.notify_all();
}

void LoopClosing::Run()
{
    SetCurrentThreadNice(SLAM_NICE_WORKER);
    mbFinished =false;

    while(1)
    {
        // 检查队列中是否有关键帧
        if(CheckNewKeyFrames())
        {
            mbProcessing.store(true, std::memory_order_release);
            // 检测闭环候选并检查共视一致性
            if(DetectLoop())
            {
               // 计算相似变换 [sR|t]
               // 单目下 s 由 RANSAC 估计
               if(ComputeSim3())
               {
                   // 执行闭环融合和位姿图优化
                   CorrectLoop();
               }
            }
        }

        ResetIfRequested();

        if(CheckFinish())
            break;

        // 消费关键帧数据库的待重建标记；重建属于本轮处理，结束后才视为空闲
        mpKeyFrameDB->RebuildIfPending();
        mbProcessing.store(false, std::memory_order_release);

        // 事件谓词等待
        {
            std::unique_lock<std::mutex> lock(mMutexEvent);
            mCvEvent.wait(lock, [this]{ return HasPendingEvent(); });
        }
    }

    SetFinish();
}

void LoopClosing::InsertKeyFrame(KeyFrame *pKF)
{
    {
        unique_lock<mutex> lock(mMutexLoopQueue);
        if(pKF->mnId!=0)
            mlpLoopKeyFrameQueue.push_back(pKF);
    }
    NotifyEvent();
}

bool LoopClosing::CheckNewKeyFrames()
{
    unique_lock<mutex> lock(mMutexLoopQueue);
    return(!mlpLoopKeyFrameQueue.empty());
}

bool LoopClosing::DetectLoop()
{
    {
        unique_lock<mutex> lock(mMutexLoopQueue);
        mpCurrentKF = mlpLoopKeyFrameQueue.front();
        mlpLoopKeyFrameQueue.pop_front();
        // 标记当前关键帧在处理期间不可被擦除
        mpCurrentKF->SetNotErase();
    }

    // 距上次闭环检测的关键帧数不足 LOOP_MIN_FRAMES_SINCE_LAST 时，仅入库不做闭环检测
    if(mpCurrentKF->mnId<mLastLoopKFid+LOOP_MIN_FRAMES_SINCE_LAST)
    {
        mpKeyFrameDB->add(mpCurrentKF);
        mpCurrentKF->SetErase();
        return false;
    }

    // 使用 HBST 树时不需要计算基于 BoW 的 minScore
    float minScore = 0;

    // 查询数据库，强制最小得分
    vector<KeyFrame*> vpCandidateKFs = mpKeyFrameDB->DetectLoopCandidates(mpCurrentKF, minScore);

    // 如果没有闭环候选，只需添加新关键帧并返回 false
    if(vpCandidateKFs.empty())
    {
        mpKeyFrameDB->add(mpCurrentKF);
        mvConsistentGroups.clear();
        mpCurrentKF->SetErase();
        return false;
    }

    // 检查闭环候选一致性：候选扩展共视组，连续多帧一致才接受闭环
    mvpEnoughConsistentCandidates.clear();

    vector<ConsistentGroup> vCurrentConsistentGroups;
    vector<bool> vbConsistentGroup(mvConsistentGroups.size(),false);
    for(size_t i=0, iend=vpCandidateKFs.size(); i<iend; i++)
    {
        KeyFrame* pCandidateKF = vpCandidateKFs[i];

        KeyFrameSet spCandidateGroup = pCandidateKF->GetConnectedKeyFrames();
        spCandidateGroup.insert(pCandidateKF);

        bool bEnoughConsistent = false;
        bool bConsistentForSomeGroup = false;
        for(size_t iG=0, iendG=mvConsistentGroups.size(); iG<iendG; iG++)
        {
            KeyFrameSet sPreviousGroup = mvConsistentGroups[iG].first;

            bool bConsistent = false;
            for(KeyFrameSet::iterator sit=spCandidateGroup.begin(), send=spCandidateGroup.end(); sit!=send;sit++)
            {
                if(sPreviousGroup.count(*sit))
                {
                    bConsistent=true;
                    bConsistentForSomeGroup=true;
                    break;
                }
            }

            if(bConsistent)
            {
                int nPreviousConsistency = mvConsistentGroups[iG].second;
                int nCurrentConsistency = nPreviousConsistency + 1;
                if(!vbConsistentGroup[iG])
                {
                    ConsistentGroup cg = make_pair(spCandidateGroup,nCurrentConsistency);
                    vCurrentConsistentGroups.push_back(cg);
                    vbConsistentGroup[iG]=true; // 同一一致性组只记录一次
                }
                if(nCurrentConsistency>=mnCovisibilityConsistencyTh && !bEnoughConsistent)
                {
                    mvpEnoughConsistentCandidates.push_back(pCandidateKF);
                    bEnoughConsistent=true; // 一致候选只加入一次
                }
            }
        }

        // 与先前任何组都不一致时，插入一个一致性计数为 0 的新组
        if(!bConsistentForSomeGroup)
        {
            ConsistentGroup cg = make_pair(spCandidateGroup,0);
            vCurrentConsistentGroups.push_back(cg);
        }
    }

    // 更新共视一致性组
    mvConsistentGroups = vCurrentConsistentGroups;

    // 将当前关键帧添加到数据库
    mpKeyFrameDB->add(mpCurrentKF);

    if(mvpEnoughConsistentCandidates.empty())
    {
        mpCurrentKF->SetErase();
        return false;
    }

    return true;
}

bool LoopClosing::ComputeSim3()
{
    // 对每个一致的闭环候选尝试计算 Sim3

    const int nInitialCandidates = mvpEnoughConsistentCandidates.size();

    // 先为每个候选计算 ORB 匹配
    // 匹配足够时设置 Sim3Solver
    ORBmatcher matcher(ORB_MATCHER_NNRATIO_LOOP,true);

    vector<Sim3Solver*> vpSim3Solvers;
    vpSim3Solvers.resize(nInitialCandidates);

    // RAII 守卫统一释放全部求解器：本函数存在多个出口，手工释放易漏；
    struct Sim3SolverArrayGuard {
        vector<Sim3Solver*>& v;
        explicit Sim3SolverArrayGuard(vector<Sim3Solver*>& vv) : v(vv) {}
        ~Sim3SolverArrayGuard() {
            for(size_t i=0; i<v.size(); ++i)
                delete v[i];
        }
    } solverGuard(vpSim3Solvers);

    vector<vector<MapPoint*> > vvpMapPointMatches;
    vvpMapPointMatches.resize(nInitialCandidates);

    vector<bool> vbDiscarded;
    vbDiscarded.resize(nInitialCandidates);

    int nCandidates=0; // 匹配度足够的候选

    for(int i=0; i<nInitialCandidates; i++)
    {
        KeyFrame* pKF = mvpEnoughConsistentCandidates[i];

        // 标记候选关键帧在处理期间不可被删除
        pKF->SetNotErase();

        if(pKF->isBad())
        {
            vbDiscarded[i] = true;
            continue;
        }

        int nmatches = matcher.SearchByHBST(mpCurrentKF,pKF,vvpMapPointMatches[i]);

        if(nmatches<LOOP_MIN_MATCHES)
        {
            vbDiscarded[i] = true;
            continue;
        }
        else
        {
            Sim3Solver* pSolver = new Sim3Solver(mpCurrentKF,pKF,vvpMapPointMatches[i]);
            pSolver->SetRansacParameters(LOOP_RANSAC_PROB, LOOP_RANSAC_MIN_INLIERS, LOOP_RANSAC_MAX_ITERS);
            vpSim3Solvers[i] = pSolver;
        }

        nCandidates++;
    }

    bool bMatch = false;

    // 轮流为每个候选执行 RANSAC 迭代，直到有一个成功或全部失败
    while(nCandidates>0 && !bMatch)
    {
        for(int i=0; i<nInitialCandidates; i++)
        {
            if(vbDiscarded[i])
                continue;

            KeyFrame* pKF = mvpEnoughConsistentCandidates[i];

            // 执行 5 次 Ransac 迭代
            vector<bool> vbInliers;
            int nInliers;
            bool bNoMore;

            Sim3Solver* pSolver = vpSim3Solvers[i];
            mcv::Mat Scm  = pSolver->iterate(SIM3_RANSAC_ITER_PER_PASS,bNoMore,vbInliers,nInliers);

            // 如果 Ransac 达到最大迭代次数，则丢弃关键帧
            if(bNoMore)
            {
                vbDiscarded[i]=true;
                nCandidates--;
            }

            // 如果 RANSAC 返回 Sim3，则执行引导匹配并使用所有对应关系进行优化
            if(!Scm.empty())
            {
                vector<MapPoint*> vpMapPointMatches(vvpMapPointMatches[i].size(), nullptr);
                for(size_t j=0, jend=vbInliers.size(); j<jend; j++)
                {
                    if(vbInliers[j])
                       vpMapPointMatches[j]=vvpMapPointMatches[i][j];
                }

                mcv::Mat R = pSolver->GetEstimatedRotation();
                mcv::Mat t = pSolver->GetEstimatedTranslation();
                const float s = pSolver->GetEstimatedScale();
                matcher.SearchBySim3(mpCurrentKF,pKF,vpMapPointMatches,s,R,t,LOOP_SEARCH_RADIUS_SIM3);

                g2o::Sim3 gScm(Converter::toMatrix3d(R),Converter::toVector3d(t),s);
                const int optimizedInliers = Optimizer::OptimizeSim3(mpCurrentKF, pKF, vpMapPointMatches, gScm, SIM3_OPT_CHI2_TH);

                // 如果优化成功，停止 ransacs 并继续
                if(optimizedInliers>=LOOP_RANSAC_MIN_INLIERS)
                {
                    bMatch = true;
                    mpMatchedKF = pKF;
                    g2o::Sim3 gSmw(Converter::toMatrix3d(pKF->GetRotation()),Converter::toVector3d(pKF->GetTranslation()),1.0);
                    mg2oScw = gScm*gSmw;
                    mScw = Converter::toCvMat(mg2oScw);

                    mvpCurrentMatchedPoints = vpMapPointMatches;
                    break;
                }
            }
        }
    }

    if(!bMatch)
    {
        for(int i=0; i<nInitialCandidates; i++)
             mvpEnoughConsistentCandidates[i]->SetErase();
        mpCurrentKF->SetErase();
        return false;
    }

    // 检索闭环关键帧及其邻居看到的地图点
    vector<KeyFrame*> vpLoopConnectedKFs = mpMatchedKF->GetVectorCovisibleKeyFrames();
    vpLoopConnectedKFs.push_back(mpMatchedKF);
    mvpLoopMapPoints.clear();
    for(vector<KeyFrame*>::iterator vit=vpLoopConnectedKFs.begin(); vit!=vpLoopConnectedKFs.end(); vit++)
    {
        KeyFrame* pKF = *vit;
        vector<MapPoint*> vpMapPoints = pKF->GetMapPointMatches();
        for(size_t i=0, iend=vpMapPoints.size(); i<iend; i++)
        {
            MapPoint* pMP = vpMapPoints[i];
            if(pMP)
            {
                if(!pMP->isBad() && pMP->mnLoopPointForKF!=mpCurrentKF->mnId)
                {
                    mvpLoopMapPoints.push_back(pMP);
                    pMP->mnLoopPointForKF=mpCurrentKF->mnId;
                }
            }
        }
    }

    // 使用计算出的 Sim3 投影查找更多匹配
    matcher.SearchByProjection(mpCurrentKF, mScw, mvpLoopMapPoints, mvpCurrentMatchedPoints,LOOP_PROJ_SEARCH_TH);

    // 如果有足够的匹配，接受闭环
    int nTotalMatches = 0;
    for(size_t i=0; i<mvpCurrentMatchedPoints.size(); i++)
    {
        if(mvpCurrentMatchedPoints[i])
            nTotalMatches++;
    }

    if(nTotalMatches>=LOOP_MIN_MATCHES_AFTER_PROJ)
    {
        for(int i=0; i<nInitialCandidates; i++)
            if(mvpEnoughConsistentCandidates[i]!=mpMatchedKF)
                mvpEnoughConsistentCandidates[i]->SetErase();
        return true;
    }
    else
    {
        for(int i=0; i<nInitialCandidates; i++)
            mvpEnoughConsistentCandidates[i]->SetErase();
        mpCurrentKF->SetErase();
        return false;
    }
}

void LoopClosing::CorrectLoop()
{
    // 如果正在运行全局 Bundle Adjustment，则中止它（join 等待线程真正退出）
    RequestStopGBA();

    // RAII 保护：确保任何分支或异常退出都能释放局部建图线程
    LocalMappingStopScope stopScope(mpLocalMapper, LOOP_LM_STOP_TIMEOUT_MS);
    if(!stopScope.isStopped())
    {
        LOGE("CorrectLoop: 局部建图线程 %d ms 内未停止，放弃本次闭环校正", LOOP_LM_STOP_TIMEOUT_MS);
        mpCurrentKF->SetErase();
        return;
    }

    // 确保当前关键帧已更新
    mpCurrentKF->UpdateConnections();

    // 检索连接到当前关键帧的关键帧，并通过传播计算校正后的 Sim3 位姿
    mvpCurrentConnectedKFs = mpCurrentKF->GetVectorCovisibleKeyFrames();
    mvpCurrentConnectedKFs.push_back(mpCurrentKF);

    KeyFrameAndPose CorrectedSim3, NonCorrectedSim3;
    CorrectedSim3[mpCurrentKF]=mg2oScw;
    // 读取位姿
    float TwcF[16];
    mpCurrentKF->GetPoseInverse(TwcF);
    mcv::Mat Twc(4,4,MCV_32F);
    memcpy(Twc.data, TwcF, 16*sizeof(float));

    // 1. 锁外计算位姿与校正 Sim3 矩阵
    for(vector<KeyFrame*>::iterator vit=mvpCurrentConnectedKFs.begin(), vend=mvpCurrentConnectedKFs.end(); vit!=vend; vit++)
    {
        KeyFrame* pKFi = *vit;
        float TiwF[16];
        pKFi->GetPose(TiwF);
        mcv::Mat Tiw(4,4,MCV_32F);
        memcpy(Tiw.data, TiwF, 16*sizeof(float));

        if(pKFi!=mpCurrentKF)
        {
            mcv::Mat Tic = Tiw*Twc;
            mcv::Mat Ric = Tic.rowRange(0,3).colRange(0,3);
            mcv::Mat tic = Tic.rowRange(0,3).col(3);
            g2o::Sim3 g2oSic(Converter::toMatrix3d(Ric),Converter::toVector3d(tic),1.0);
            g2o::Sim3 g2oCorrectedSiw = g2oSic*mg2oScw;
            CorrectedSim3[pKFi]=g2oCorrectedSiw;
        }

        mcv::Mat Riw = Tiw.rowRange(0,3).colRange(0,3);
        mcv::Mat tiw = Tiw.rowRange(0,3).col(3);
        g2o::Sim3 g2oSiw(Converter::toMatrix3d(Riw),Converter::toVector3d(tiw),1.0);
        NonCorrectedSim3[pKFi]=g2oSiw;
    }

    // 2. 锁外预计算 SE3 矩阵
    KeyFrameMap<mcv::Mat> mapCorrectedPoses;
    for(vector<KeyFrame*>::iterator vit=mvpCurrentConnectedKFs.begin(), vend=mvpCurrentConnectedKFs.end(); vit!=vend; vit++)
    {
        KeyFrame* pKFi = *vit;
        g2o::Sim3 g2oCorrectedSiw = CorrectedSim3[pKFi];
        Eigen::Matrix3d eigR = g2oCorrectedSiw.rotation().toRotationMatrix();
        Eigen::Vector3d eigt = g2oCorrectedSiw.translation();
        double s = g2oCorrectedSiw.scale();
        eigt *=(1./s); //[R t/s;0 1]
        mapCorrectedPoses[pKFi] = Converter::toCvSE3(eigR,eigt);
    }

    {
        unique_lock<mutex> lock(mpMap->mMutexMapUpdate);

        // 校正当前关键帧及其邻居观测到的所有地图点，使它们与闭环的另一侧对齐
        for(KeyFrameAndPose::iterator mit=CorrectedSim3.begin(), mend=CorrectedSim3.end(); mit!=mend; mit++)
        {
            KeyFrame* pKFi = mit->first;
            g2o::Sim3 g2oCorrectedSiw = mit->second;
            g2o::Sim3 g2oCorrectedSwi = g2oCorrectedSiw.inverse();
            g2o::Sim3 g2oSiw = NonCorrectedSim3[pKFi];

            // 结合律预合成：T = S_cwi·S_iw 对该 KF 全部地图点恒定，提前合成后每点只需一次 Sim3::map
            const g2o::Sim3 g2oTsc = g2oCorrectedSwi * g2oSiw;

            vector<MapPoint*> vpMPsi = pKFi->GetMapPointMatches();
            for(size_t iMP=0, endMPi = vpMPsi.size(); iMP<endMPi; iMP++)
            {
                MapPoint* pMPi = vpMPsi[iMP];
                if(!pMPi || pMPi->isBad() || pMPi->mnCorrectedByKF==mpCurrentKF->mnId)
                    continue;

                // 使用未校正的位姿投影，并使用校正后的位姿反向投影
                mcv::Mat P3Dw = pMPi->GetWorldPos();
                Eigen::Matrix<double,3,1> eigP3Dw = Converter::toVector3d(P3Dw);
                Eigen::Matrix<double,3,1> eigCorrectedP3Dw = g2oTsc.map(eigP3Dw);

                pMPi->SetWorldPos(Converter::toCvMat(eigCorrectedP3Dw));
                pMPi->mnCorrectedByKF = mpCurrentKF->mnId;
                pMPi->mnCorrectedReference = pKFi->mnId;
                pMPi->UpdateNormalAndDepth();
            }

            // 更新关键帧位姿，使用锁外预计算好的矩阵
            pKFi->SetPose(mapCorrectedPoses[pKFi]);
        }

        // 开始闭环融合，更新匹配的地图点，如果重复则替换
        for(size_t i=0; i<mvpCurrentMatchedPoints.size(); i++)
        {
            if(mvpCurrentMatchedPoints[i])
            {
                MapPoint* pLoopMP = mvpCurrentMatchedPoints[i];
                MapPoint* pCurMP = mpCurrentKF->GetMapPoint(i);
                if(pCurMP)
                    pCurMP->Replace(pLoopMP);
                else
                {
                    mpCurrentKF->AddMapPoint(pLoopMP,i);
                    pLoopMP->AddObservation(mpCurrentKF,i);
                    pLoopMP->ComputeDistinctiveDescriptors();
                }
            }
        }
    }

    // 将闭环关键帧邻域内观测到的地图点投影到当前关键帧和邻居关键帧中，并融合重复点
    SearchAndFuse(CorrectedSim3);

    // 地图点融合后，会在共视图中出现连接闭环两侧的新链接
    KeyFrameMap<KeyFrameSet> LoopConnections;

    for(vector<KeyFrame*>::iterator vit=mvpCurrentConnectedKFs.begin(), vend=mvpCurrentConnectedKFs.end(); vit!=vend; vit++)
    {
        KeyFrame* pKFi = *vit;
        vector<KeyFrame*> vpPreviousNeighbors = pKFi->GetVectorCovisibleKeyFrames();

        // 更新连接关系，检测新链接
        pKFi->UpdateConnections();
        LoopConnections[pKFi]=pKFi->GetConnectedKeyFrames();
        for(vector<KeyFrame*>::iterator vit_prev=vpPreviousNeighbors.begin(), vend_prev=vpPreviousNeighbors.end(); vit_prev!=vend_prev; vit_prev++)
        {
            LoopConnections[pKFi].erase(*vit_prev);
        }
        for(vector<KeyFrame*>::iterator vit2=mvpCurrentConnectedKFs.begin(), vend2=mvpCurrentConnectedKFs.end(); vit2!=vend2; vit2++)
        {
            LoopConnections[pKFi].erase(*vit2);
        }
    }

    // 优化图结构
    Optimizer::OptimizeEssentialGraph(mpMap, mpMatchedKF, mpCurrentKF, NonCorrectedSim3, CorrectedSim3, LoopConnections);

    mpMap->InformNewBigChange();

    // 添加闭环边
    mpMatchedKF->AddLoopEdge(mpCurrentKF);
    mpCurrentKF->AddLoopEdge(mpMatchedKF);

    // 启动新线程执行全局光束法调整（标志与线程对象都在 mMutexGBA 下写，RequestStopGBA/isRunningGBA 在同一把锁下读）
    {
        unique_lock<mutex> lock(mMutexGBA);
        mbRunningGBA = true;
        mbFinishedGBA = false;
        mbStopGBA = false;
        mpThreadGBA = new thread(&LoopClosing::RunGlobalBundleAdjustment,this,mpCurrentKF->mnId);
    }

    // 闭环完成，释放局部建图线程（只释放本函数这一份停止请求；析构时不会再次释放）
    stopScope.release();

    mLastLoopKFid = mpCurrentKF->mnId;
    mpCurrentKF->SetErase(); // 闭环完成，平衡最初的 SetNotErase()
}

void LoopClosing::SearchAndFuse(const KeyFrameAndPose &CorrectedPosesMap)
{
    ORBmatcher matcher(ORB_MATCHER_NNRATIO_FUSE);

    for(KeyFrameAndPose::const_iterator mit=CorrectedPosesMap.begin(), mend=CorrectedPosesMap.end(); mit!=mend;mit++)
    {
        KeyFrame* pKF = mit->first;

        g2o::Sim3 g2oScw = mit->second;
        mcv::Mat cvScw = Converter::toCvMat(g2oScw);

        vector<MapPoint*> vpReplacePoints(mvpLoopMapPoints.size(),nullptr);
        matcher.Fuse(pKF,cvScw,mvpLoopMapPoints,LOOP_FUSE_SEARCH_TH,vpReplacePoints);

        unique_lock<mutex> lock(mpMap->mMutexMapUpdate);
        const int nLP = mvpLoopMapPoints.size();
        for(int i=0; i<nLP;i++)
        {
            MapPoint* pRep = vpReplacePoints[i];
            if(pRep)
            {
                pRep->Replace(mvpLoopMapPoints[i]);
            }
        }
    }
}

void LoopClosing::ClearQueue()
{
    unique_lock<mutex> lock(mMutexLoopQueue);
    mlpLoopKeyFrameQueue.clear();
}

void LoopClosing::RequestReset()
{
    RequestStopGBA();
    {
        unique_lock<mutex> lock(mMutexReset);
        mbResetRequested.store(true);
        {
            unique_lock<mutex> completeLock(mMutexResetComplete);
            mbResetComplete = false;
        }
    }
    NotifyEvent();
}

void LoopClosing::ResetIfRequested()
{
    unique_lock<mutex> lock(mMutexReset);
    if(mbResetRequested.load())
    {
        ClearQueue(); // 插入端（LocalMapping）持 mMutexLoopQueue，清空必须持同一把锁
        mLastLoopKFid=0;
        mbResetRequested=false;
        {
            unique_lock<mutex> completeLock(mMutexResetComplete);
            mbResetComplete = true;
        }
        mCvResetComplete.notify_all();
    }
}

void LoopClosing::WaitForResetComplete()
{
    unique_lock<mutex> lock(mMutexResetComplete);
    bool bComplete = mCvResetComplete.wait_for(lock, std::chrono::milliseconds(ORB_SLAM2::RESET_COMPLETE_TIMEOUT_MS), [this]{ return mbResetComplete; });
    if(!bComplete)
        LOGE("回环线程重置超时，本轮地图对象将被延后释放");
    mbResetComplete = false;
}

void LoopClosing::RequestStopGBA()
{
    std::thread* pToJoin = nullptr;
    {
        unique_lock<mutex> lock(mMutexGBA);
        if(mpThreadGBA)
        {
            mbStopGBA = true;
            mnFullBAIdx++; // 使 GBA 线程末尾的 idx 校验判定"已被中止"
            pToJoin = mpThreadGBA;
            mpThreadGBA = nullptr; // GBA 线程自身收尾时看到空指针会跳过 detach/delete
        }
        else if(mbRunningGBA)
        {
            // 线程对象已被自然完成路径回收，仅置停止标志让残余优化尽快退出
            mbStopGBA = true;
            mnFullBAIdx++;
        }
    }
    if(pToJoin)
    {
        if(pToJoin->joinable())
            pToJoin->join();
        delete pToJoin;
    }
}

void LoopClosing::RunGlobalBundleAdjustment(unsigned long nLoopKF)
{
    SetCurrentThreadNice(SLAM_NICE_WORKER);
    try
    {

        int idx;
        {
            unique_lock<mutex> lock(mMutexGBA);
            idx = mnFullBAIdx;
        }
        Optimizer::GlobalBundleAdjustemnt(mpMap,GBA_ITERATIONS,&mbStopGBA,nLoopKF,false);

        // 全局BA未覆盖新关键帧时通过生成树传播校正
        // 仅在读写 idx 与标志时持有 mMutexGBA，等待建图线程停止与传播过程都在锁外
        bool bAborted;
        {
            unique_lock<mutex> lock(mMutexGBA);
            bAborted = (idx != mnFullBAIdx) || mbStopGBA;
        }

        if(!bAborted)
        {
            LocalMappingStopScope stopScope(mpLocalMapper, GBA_LM_STOP_TIMEOUT_MS);
            bool bProceed = stopScope.isStopped();
            if(bProceed)
            {
                unique_lock<mutex> lock(mMutexGBA);
                bProceed = (idx == mnFullBAIdx) && !mbStopGBA;
            }
            if(!bProceed)
            {
                LOGE("GBA 传播被跳过：建图线程未停止或 GBA 已被中止");
            }
            else
            {
                unique_lock<mutex> mapLock(mpMap->mMutexMapUpdate);

                // 从地图的原点关键帧开始校正关键帧
                list<KeyFrame*> lpKFtoCheck;
                for(KeyFrame* pOrigin : mpMap->mvpKeyFrameOrigins)
                {
                    if(pOrigin && !pOrigin->isBad())
                    {
                        if(pOrigin->mTcwGBA.empty())
                        {
                            pOrigin->mTcwGBA = pOrigin->GetPose();
                            pOrigin->mnBAGlobalForKF = nLoopKF;
                        }
                        lpKFtoCheck.push_back(pOrigin);
                    }
                }

                // 若原点列表为空，从地图中选取 ID 最小的有效关键帧作为遍历根节点
                if(lpKFtoCheck.empty())
                {
                    vector<KeyFrame*> vpAllKFs = mpMap->GetAllKeyFrames();
                    KeyFrame* pMinKF = nullptr;
                    for(KeyFrame* pK : vpAllKFs)
                    {
                        if(pK && !pK->isBad())
                        {
                            if(!pMinKF || pK->mnId < pMinKF->mnId)
                                pMinKF = pK;
                        }
                    }
                    if(pMinKF)
                    {
                        if(pMinKF->mTcwGBA.empty())
                        {
                            pMinKF->mTcwGBA = pMinKF->GetPose();
                            pMinKF->mnBAGlobalForKF = nLoopKF;
                        }
                        lpKFtoCheck.push_back(pMinKF);
                    }
                }

                while(!lpKFtoCheck.empty())
                {
                    KeyFrame* pKF = lpKFtoCheck.front();
                    lpKFtoCheck.pop_front();
                    if(!pKF || pKF->isBad())
                        continue;

                    if(pKF->mTcwGBA.empty())
                    {
                        pKF->mTcwGBA = pKF->GetPose();
                        pKF->mnBAGlobalForKF = nLoopKF;
                    }

                    const KeyFrameSet sChilds = pKF->GetChilds();
                    mcv::Mat Twc = pKF->GetPoseInverse();
                    for(KeyFrameSet::const_iterator sit=sChilds.begin();sit!=sChilds.end();sit++)
                    {
                        KeyFrame* pChild = *sit;
                        if(!pChild || pChild->isBad())
                            continue;
                        if(pChild->mnBAGlobalForKF!=nLoopKF)
                        {
                            mcv::Mat Tchildc = pChild->GetPose()*Twc;
                            if(!Tchildc.empty() && !pKF->mTcwGBA.empty() && Tchildc.cols == pKF->mTcwGBA.rows)
                            {
                                pChild->mTcwGBA = Tchildc*pKF->mTcwGBA;
                            }
                            else
                            {
                                pChild->mTcwGBA = pChild->GetPose();
                            }
                            pChild->mnBAGlobalForKF=nLoopKF;
                            lpKFtoCheck.push_back(pChild);
                        }
                    }

                    pKF->mTcwBefGBA = pKF->GetPose();
                    if(!pKF->mTcwGBA.empty())
                        pKF->SetPose(pKF->mTcwGBA);
                }

                // 校正地图点
                const vector<MapPoint*> vpMPs = mpMap->GetAllMapPoints();
                vector<MapPoint*> vpToUpdateNormal;
                vpToUpdateNormal.reserve(vpMPs.size());

                for(size_t i=0; i<vpMPs.size(); i++)
                {
                    MapPoint* pMP = vpMPs[i];

                    if(!pMP || pMP->isBad())
                        continue;

                    if(pMP->mnBAGlobalForKF==nLoopKF)
                    {
                        // 已参与全局 BA 的点直接采用 BA 结果
                        if(!pMP->mPosGBA.empty())
                            pMP->SetWorldPos(pMP->mPosGBA);
                    }
                    else
                    {
                        // 根据其参考关键帧的校正进行更新
                        KeyFrame* pRefKF = pMP->GetReferenceKeyFrame();

                        if(pRefKF && !pRefKF->isBad() && pRefKF->mnBAGlobalForKF==nLoopKF && !pRefKF->mTcwBefGBA.empty())
                        {
                            // 映射到未校正的相机
                            mcv::Mat Rcw = pRefKF->mTcwBefGBA.rowRange(0,3).colRange(0,3);
                            mcv::Mat tcw = pRefKF->mTcwBefGBA.rowRange(0,3).col(3);
                            mcv::Mat Xc = Rcw*pMP->GetWorldPos()+tcw;

                            // 使用校正后的相机反向投影
                            mcv::Mat Twc = pRefKF->GetPoseInverse();
                            mcv::Mat Rwc = Twc.rowRange(0,3).colRange(0,3);
                            mcv::Mat twc = Twc.rowRange(0,3).col(3);

                            pMP->SetWorldPos(Rwc*Xc+twc);
                        }
                    }

                    vpToUpdateNormal.push_back(pMP);
                }

                mpMap->InformNewBigChange();
                mapLock.unlock(); // 提前释放 mMutexMapUpdate

                for(MapPoint* pMP : vpToUpdateNormal)
                {
                    if(pMP && !pMP->isBad())
                        pMP->UpdateNormalAndDepth();
                }
            }
            stopScope.release();
        }

        {
            unique_lock<mutex> lock(mMutexGBA);
            // 被新闭环中止的 GBA 也必须复位标志，否则 isRunningGBA() 将永远为 true。
            // 若被中止，线程对象已由中止方（RequestStopGBA）接管并 join，mpThreadGBA 为空。
            mbFinishedGBA = true;
            mbRunningGBA = false;
            if(mpThreadGBA)
            {
                mpThreadGBA->detach();
                delete mpThreadGBA;
                mpThreadGBA = nullptr;
            }
        }
    }
    catch(const std::exception& e)
    {
        LOGE("RunGlobalBundleAdjustment 异常: %s", e.what());
        unique_lock<mutex> lock(mMutexGBA);
        mbFinishedGBA = true;
        mbRunningGBA = false;
        if(mpThreadGBA)
        {
            mpThreadGBA->detach();
            delete mpThreadGBA;
            mpThreadGBA = nullptr;
        }
    }
    catch(...)
    {
        LOGE("RunGlobalBundleAdjustment 未知异常");
        unique_lock<mutex> lock(mMutexGBA);
        mbFinishedGBA = true;
        mbRunningGBA = false;
        if(mpThreadGBA)
        {
            mpThreadGBA->detach();
            delete mpThreadGBA;
            mpThreadGBA = nullptr;
        }
    }
}

void LoopClosing::RequestFinish()
{
    // 请求结束闭环检测线程
    {
        unique_lock<mutex> lock(mMutexFinish);
        mbFinishRequested.store(true);
    }
    NotifyEvent();
}

bool LoopClosing::CheckFinish()
{
    // 检查是否请求结束
    unique_lock<mutex> lock(mMutexFinish);
    return mbFinishRequested.load();
}

void LoopClosing::SetFinish()
{
    // 设置结束状态
    unique_lock<mutex> lock(mMutexFinish);
    mbFinished = true;
}

bool LoopClosing::isFinished()
{
    // 检查是否已完成
    unique_lock<mutex> lock(mMutexFinish);
    return mbFinished;
}

} // namespace ORB_SLAM2