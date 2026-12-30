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
#include "Converter.h"
#include "Optimizer.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/hyper_graph_action.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_eigen.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/g2o/g2o/core/jacobian_workspace.h"
#include "../Thirdparty/Eigen/StdVector"
#include <mutex>
#include <limits>
#include <cmath>
#include <cstring>
#include <functional>

namespace ORB_SLAM2
{

void Optimizer::GlobalBundleAdjustemnt(Map* pMap, int nIterations, bool* pbStopFlag, const unsigned long nLoopKF, const bool bRobust, const std::atomic<bool>* cancel)
{
    vector<KeyFrame*> vpKFs = pMap->GetAllKeyFrames();
    vector<MapPoint*> vpMP = pMap->GetAllMapPoints();
    BundleAdjustment(vpKFs,vpMP,nIterations,pbStopFlag, nLoopKF, bRobust, cancel);
}

void Optimizer::BundleAdjustment(const vector<KeyFrame *> &vpKFs, const vector<MapPoint *> &vpMP,
                                 int nIterations, bool* pbStopFlag, const unsigned long nLoopKF, const bool bRobust, const std::atomic<bool>* cancel)
{
    // 空优化保护：无关键帧或无地图点时直接返回
    if(vpKFs.empty() || vpMP.empty())
        return;

    vector<bool> vbNotIncludedMP;
    vbNotIncludedMP.resize(vpMP.size());

    g2o::SparseOptimizer optimizer;
    g2o::BlockSolver_6_3::LinearSolverType * linearSolver;

    linearSolver = new g2o::LinearSolverEigen<g2o::BlockSolver_6_3::PoseMatrixType>();

    g2o::BlockSolver_6_3 * solver_ptr = new g2o::BlockSolver_6_3(linearSolver);

    g2o::OptimizationAlgorithmLevenberg* solver = new g2o::OptimizationAlgorithmLevenberg(solver_ptr);
    optimizer.setAlgorithm(solver);

    optimizer.setAtomicStopFlag(cancel);
    if(pbStopFlag)
        optimizer.setForceStopFlag(pbStopFlag);

    long unsigned int maxKFid = 0;

    // 顶点指针数组（按 id 索引）
    std::vector<g2o::OptimizableGraph::Vertex*> vAllVertices;

    // 找到本图的原点关键帧作为固定锚点
    KeyFrame* pOriginKF = nullptr;
    for(size_t i=0; i<vpKFs.size(); i++)
    {
        if(vpKFs[i] && !vpKFs[i]->isBad() && vpKFs[i]->IsOrigin())
        {
            pOriginKF = vpKFs[i];
            break;
        }
    }
    // 若无显式标记为原点的KF，以ID最小的有效KF作为固定锚点
    if(!pOriginKF)
    {
        for(size_t i=0; i<vpKFs.size(); i++)
        {
            if(vpKFs[i] && !vpKFs[i]->isBad())
            {
                if(!pOriginKF || vpKFs[i]->mnId < pOriginKF->mnId)
                    pOriginKF = vpKFs[i];
            }
        }
    }

    // 设置关键帧顶点
    for(size_t i=0; i<vpKFs.size(); i++)
    {
        KeyFrame* pKF = vpKFs[i];
        if(pKF->isBad())
            continue;
        g2o::VertexSE3Expmap * vSE3 = new g2o::VertexSE3Expmap();
        // 读取位姿
        float poseF[16];
        pKF->GetPose(poseF);
        Eigen::Matrix<double,3,3> R;
        R << poseF[0], poseF[1], poseF[2],
             poseF[4], poseF[5], poseF[6],
             poseF[8], poseF[9], poseF[10];
        Eigen::Matrix<double,3,1> t(poseF[3], poseF[7], poseF[11]);
        vSE3->setEstimate(g2o::SE3Quat(R, t));
        vSE3->setId(pKF->mnId);
        vSE3->setFixed(pKF == pOriginKF);
        optimizer.addVertex(vSE3);
        if((size_t)pKF->mnId >= vAllVertices.size())
            vAllVertices.resize((size_t)pKF->mnId + 1, nullptr);
        vAllVertices[pKF->mnId] = vSE3;
        if(pKF->mnId>maxKFid)
            maxKFid=pKF->mnId;
    }

    const float thHuber2D = OPTIMIZER_HUBER_TH_2D; // Huber 核阈值
    const float thHuber3D = OPTIMIZER_HUBER_TH_3D; // 卡方检验阈值(7.815对应的平方根)

    // 设置地图点顶点
    for(size_t i=0; i<vpMP.size(); i++)
    {
        MapPoint* pMP = vpMP[i];
        if(pMP->isBad())
            continue;
        g2o::VertexSBAPointXYZ* vPoint = new g2o::VertexSBAPointXYZ();
        mcv::Point3f p3f;
        pMP->GetWorldPos(p3f);
        vPoint->setEstimate(Converter::toVector3d(p3f));
        const int id = pMP->mnId+maxKFid+1;
        vPoint->setId(id);
        vPoint->setMarginalized(true);
        optimizer.addVertex(vPoint);
        if((size_t)id >= vAllVertices.size())
            vAllVertices.resize((size_t)id + 1, nullptr);
        vAllVertices[id] = vPoint;

       const KeyFrameMap<size_t> observations = pMP->GetObservations();

        int nEdges = 0;
        // 设置边
        for(KeyFrameMap<size_t>::const_iterator mit=observations.begin(); mit!=observations.end(); mit++)
        {

            KeyFrame* pKF = mit->first;
            if(pKF->isBad() || pKF->mnId>maxKFid)
                continue;

            nEdges++;

            const mcv::KeyPoint &kpUn = pKF->mvKeysUn[mit->second];

            // 单目模式只使用2D投影边
            Eigen::Matrix<double,2,1> obs;
            obs << kpUn.pt.x, kpUn.pt.y;

            g2o::OptimizableGraph::Vertex* v0 = vAllVertices[id];
            g2o::OptimizableGraph::Vertex* v1 = vAllVertices[pKF->mnId];

            if(!v0 || !v1)
            {
                continue;
            }

            g2o::EdgeSE3ProjectXYZ* e = new g2o::EdgeSE3ProjectXYZ();
            if(!e)
            {
                continue;
            }

            try {
                e->setVertex(0, v0);
                e->setVertex(1, v1);
                e->setMeasurement(obs);
                const float &invSigma2 = pKF->mvInvLevelSigma2[kpUn.octave];
                e->setInformation(Eigen::Matrix2d::Identity()*invSigma2);

                if(bRobust)
                {
                    g2o::RobustKernelHuber* rk = new g2o::RobustKernelHuber;
                    e->setRobustKernel(rk);
                    rk->setDelta(thHuber2D);
                }

                e->fx = pKF->fx;
                e->fy = pKF->fy;
                e->cx = pKF->cx;
                e->cy = pKF->cy;

                optimizer.addEdge(e);
            } catch (...) {
                delete e;
                continue;
            }
        }

        if(nEdges==0)
        {
            optimizer.removeVertex(vPoint);
            vAllVertices[id] = nullptr;
            vbNotIncludedMP[i]=true;
        }
        else
        {
            vbNotIncludedMP[i]=false;
        }
    }

    optimizer.initializeOptimization();
    // 空优化保护：active（非固定）顶点为 0 时跳过
    if(optimizer.activeVertices().empty())
    {
        // 确保所有参与的非 bad KF 的 mTcwGBA 被有效赋为当前位姿，防止后续传播空矩阵崩溃
        if(nLoopKF != 0)
        {
            for(size_t i=0; i<vpKFs.size(); i++)
            {
                KeyFrame* pKF = vpKFs[i];
                if(pKF && !pKF->isBad())
                {
                    pKF->mTcwGBA = pKF->GetPose();
                    pKF->mnBAGlobalForKF = nLoopKF;
                }
            }
        }
        return;
    }
    optimizer.optimize(nIterations);

    // 关键帧
    for(size_t i=0; i<vpKFs.size(); i++)
    {
        KeyFrame* pKF = vpKFs[i];
        if(!pKF || pKF->isBad())
            continue;
        g2o::VertexSE3Expmap* vSE3 = static_cast<g2o::VertexSE3Expmap*>(optimizer.vertex(pKF->mnId));
        if(!vSE3)
            continue;
        g2o::SE3Quat SE3quat = vSE3->estimate();
        if(nLoopKF==0)
        {
            pKF->SetPose(Converter::toCvMat(SE3quat));
        }
        else
        {
            pKF->mTcwGBA.create(4,4,MCV_32F);
            Converter::toCvMat(SE3quat).copyTo(pKF->mTcwGBA);
            pKF->mnBAGlobalForKF = nLoopKF;
        }
    }

    // 点
    for(size_t i=0; i<vpMP.size(); i++)
    {
        if(vbNotIncludedMP[i])
            continue;

        MapPoint* pMP = vpMP[i];

        if(!pMP || pMP->isBad())
            continue;
        g2o::VertexSBAPointXYZ* vPoint = static_cast<g2o::VertexSBAPointXYZ*>(optimizer.vertex(pMP->mnId+maxKFid+1));
        if(!vPoint)
            continue;

        if(nLoopKF==0)
        {
            pMP->SetWorldPos(Converter::toCvMat(vPoint->estimate()));
            pMP->UpdateNormalAndDepth();
        }
        else
        {
            pMP->mPosGBA.create(3,1,MCV_32F);
            Converter::toCvMat(vPoint->estimate()).copyTo(pMP->mPosGBA);
            pMP->mnBAGlobalForKF = nLoopKF;
        }
    }

}

namespace
{

// 位姿优化的边：鲁棒核由复用池持有，摘除时不释放
struct PoseOptEdge : public g2o::EdgeSE3ProjectXYZOnlyPose
{
    bool positiveDepth = false;
    void computeError() override {
        const auto* camera = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
        const Eigen::Vector3d point = camera->estimate().map(Xw);
        positiveDepth = point.z() > 0. && std::isfinite(point.z());
        if (positiveDepth) _error = _measurement - cam_project(point);
        else _error.setConstant(std::numeric_limits<double>::infinity());
    }
    void AttachRobustKernel(g2o::RobustKernel* k) { _robustKernel = k; }
    void DetachRobustKernel() { _robustKernel = nullptr; }
};

// 单顶点位姿优化的线程局部复用状态：顶点、边、鲁棒核、雅可比工作区与稠密求解器只分配一次
// 数值计算全部调用 g2o 自身的顶点/边实现，与通用稀疏框架求解同一问题时逐位一致
struct PoseOptCache
{
    g2o::VertexSE3Expmap* v = nullptr;
    double* hessian = nullptr;
    std::vector<PoseOptEdge*> edges;
    std::vector<g2o::RobustKernelHuber*> kernels;
    std::vector<size_t> vnIndexEdge;
    std::vector<PoseOptEdge*> active;
    g2o::JacobianWorkspace ws;
    bool wsReady = false;
    Eigen::MatrixXd H;
    Eigen::LDLT<Eigen::MatrixXd> ldlt;
    double b[6];
    // 与 g2o 块求解器的解向量相同：首次清零，之后跨调用保留（LDLT 非正定时更新沿用上一次的解）
    double x[6];
    // Levenberg 状态
    double lambda = 0.0;
    int ni = 2;
    int nBad = 0;

    PoseOptCache()
    {
        v = new g2o::VertexSE3Expmap();
        v->setId(0);
        v->setFixed(false);
        hessian = static_cast<double*>(Eigen::internal::aligned_malloc(36 * sizeof(double)));
        v->mapHessianMemory(hessian);
        std::memset(b, 0, sizeof(b));
        std::memset(x, 0, sizeof(x));
    }

    ~PoseOptCache()
    {
        for (size_t i = 0; i < edges.size(); ++i)
        {
            edges[i]->DetachRobustKernel();
            delete edges[i];
        }
        for (size_t i = 0; i < kernels.size(); ++i)
            delete kernels[i];
        delete v;
        Eigen::internal::aligned_free(hessian);
    }

    PoseOptEdge* EdgeAt(size_t k)
    {
        while (edges.size() <= k)
        {
            edges.push_back(new PoseOptEdge());
            kernels.push_back(new g2o::RobustKernelHuber());
        }
        return edges[k];
    }

    // 对应 SparseOptimizer::computeActiveErrors
    void ComputeActiveErrors()
    {
        for (size_t k = 0; k < active.size(); ++k)
            active[k]->computeError();
    }

    // 对应 SparseOptimizer::activeRobustChi2
    double ActiveRobustChi2() const
    {
        Eigen::Vector3d rho;
        double chi = 0.0;
        for (size_t k = 0; k < active.size(); ++k)
        {
            const PoseOptEdge* e = active[k];
            if (e->robustKernel())
            {
                e->robustKernel()->robustify(e->chi2(), rho);
                chi += rho[0];
            }
            else
                chi += e->chi2();
        }
        return chi;
    }

    // 对应 BlockSolver::buildSystem：清零海森块与 b，逐条活动边线性化并累加二次型
    void BuildSystem()
    {
        v->clearQuadraticForm();
        Eigen::Map<Eigen::Matrix<double, 6, 6> >(hessian).setZero();
        for (size_t k = 0; k < active.size(); ++k)
        {
            static_cast<g2o::OptimizableGraph::Edge*>(active[k])->linearizeOplus(ws);
            active[k]->constructQuadraticForm();
        }
        v->copyB(b);
    }

    // 对应 LinearSolverDense::solve
    bool Solve()
    {
        if (H.cols() != 6)
            H.resize(6, 6);
        H.block(0, 0, 6, 6) = v->A();
        Eigen::VectorXd::MapType xvec(x, 6);
        Eigen::VectorXd::ConstMapType bvec(b, 6);
        ldlt.compute(H);
        if (ldlt.info() == Eigen::Success && ldlt.isPositive() && ldlt.vectorD().minCoeff() > 0.)
        {
            xvec = ldlt.solve(bvec);
            return xvec.allFinite();
        }
        return false;
    }

    // 对应 OptimizationAlgorithmLevenberg::computeScale
    double ComputeScale() const
    {
        double scale = 0.;
        for (int j = 0; j < 6; j++)
            scale += x[j] * (lambda * x[j] + b[j]);
        return scale;
    }

    // 对应本工程改版的 OptimizationAlgorithmLevenberg::solve；返回 false 表示终止
    bool LevenbergIteration(int iteration)
    {
        // 首步误差已在筛选活动边时计算，后续复用上一次接受的投影。
        double currentChi = ActiveRobustChi2();
        if (!std::isfinite(currentChi)) return false;
        double tempChi = currentChi;
        double prevChi = currentChi;
        const double iniChi = currentChi;

        BuildSystem();

        if (iteration == 0)
        {
            double maxDiagonal = 0.;
            for (int j = 0; j < 6; ++j)
                maxDiagonal = std::max(std::fabs(v->hessian(j, j)), maxDiagonal);
            lambda = 1e-5 * maxDiagonal;
            ni = 2;
            nBad = 0;
        }

        double rho = 0;
        int qmax = 0;
        const int maxTrials = 10;
        do
        {
            v->push();
            Eigen::Matrix<double, 6, 1> diagBackup = v->A().diagonal();
            v->A().diagonal().array() += lambda;
            const bool ok2 = Solve();
            v->A().diagonal() = diagBackup;
            const double predicted = ok2 ? ComputeScale() : 0.;
            rho = -1.;
            if (predicted > 0. && std::isfinite(predicted)) {
                v->oplus(x);
                ComputeActiveErrors();
                tempChi = ActiveRobustChi2();
                if (std::isfinite(tempChi)) rho = (currentChi - tempChi)/(predicted + 1e-3);
            } else if (ok2 && predicted == 0.) {
                rho = 0.;
            }

            if (rho > 0 && std::isfinite(tempChi))
            {
                if (rho > 0.75)
                    lambda *= 1./3.;
                else if (rho > 0.25)
                    lambda *= 2./3.;
                ni = 2;
                currentChi = tempChi;
                v->discardTop();
                if (qmax > 0 && std::abs(currentChi - prevChi) < 1e-8 * std::max(currentChi, 1e-15))
                    break;
                prevChi = currentChi;
            }
            else
            {
                if (rho > -0.25)
                    lambda *= 1.5;
                else
                {
                    lambda *= ni;
                    ni *= 2;
                }
                v->pop();
            }
            qmax++;
        } while (rho < 0 && qmax < maxTrials);

        if (qmax == maxTrials || !(rho > 0.)) {
            // pop 只恢复顶点，分类前按已接受位姿重算边误差。
            ComputeActiveErrors();
            return false;
        }

        if ((iniChi - currentChi) * 1e3 < iniChi)
            nBad++;
        else
            nBad = 0;

        if (nBad >= 3)
            return false;

        return true;
    }
};

} // namespace

int Optimizer::PoseOptimization(Frame *pFrame, bool loadedCoordinates)
{
    thread_local PoseOptCache cache;

    int nInitialCorrespondences=0;

    // 设置地图点观测边（顺序即 g2o 中边的插入顺序）
    const int N = pFrame->N;
    cache.vnIndexEdge.clear();
    size_t nEdges = 0;

    const float deltaMono = OPTIMIZER_HUBER_TH_2D; // Huber 核阈值
    for(int i=0; i<N; i++)
    {
        MapPoint* pMP = pFrame->mvpMapPoints[i];
        if(pMP)
        {
            // 加载的地图点处于 Map-world 历史坐标系，绝不能混入当前本地 SLAM 帧的位姿优化中
            if (pMP->mbFromLoadedMap && !loadedCoordinates)
                continue;

            nInitialCorrespondences++;
            pFrame->mvbOutlier[i] = false;

            Eigen::Matrix<double,2,1> obs;
            const mcv::KeyPoint &kpUn = pFrame->mvKeysUn[i];
            obs << kpUn.pt.x, kpUn.pt.y;

            PoseOptEdge* e = cache.EdgeAt(nEdges);
            e->setVertex(0, cache.v);
            e->setMeasurement(obs);
            const float invSigma2 = pFrame->mvInvLevelSigma2[kpUn.octave];
            e->setInformation(Eigen::Matrix2d::Identity()*invSigma2);
            e->setLevel(0);

            g2o::RobustKernelHuber* rk = cache.kernels[nEdges];
            rk->setDelta(deltaMono);
            e->AttachRobustKernel(rk);

            e->fx = pFrame->fx;
            e->fy = pFrame->fy;
            e->cx = pFrame->cx;
            e->cy = pFrame->cy;
            mcv::Point3f p3f;
            pMP->GetWorldPos(p3f);
            e->Xw[0] = p3f.x;
            e->Xw[1] = p3f.y;
            e->Xw[2] = p3f.z;

            cache.vnIndexEdge.push_back(i);
            ++nEdges;
        }
    }

    if(nInitialCorrespondences<POSE_OPT_MIN_CORRESPONDENCES) {
        return 0;
    }

    if(!cache.wsReady)
    {
        cache.ws.updateSize(cache.edges[0]);
        cache.ws.allocate();
        cache.wsReady = true;
    }

    // 分 4 轮优化，每轮后将观测重新划分为内点与外点
    // 外点不参与下一轮，末轮可重新判定为内点
    const float chi2Mono[4]={OPTIMIZER_CHI2_TH_2D,OPTIMIZER_CHI2_TH_2D,OPTIMIZER_CHI2_TH_2D,OPTIMIZER_CHI2_TH_2D};
    const int its[POSE_OPT_PASSES]={POSE_OPT_PASS_ITERS,POSE_OPT_PASS_ITERS,POSE_OPT_PASS_ITERS,POSE_OPT_PASS_ITERS};

    int nBad=0;
    for(size_t it=0; it<POSE_OPT_PASSES; it++)
    {
        cache.v->setEstimate(Converter::toSE3Quat(pFrame->mTcw));
        // 只在每轮起点剔除无效观测。LM 试探步保持相同边集，跨过相机平面的步仍会被拒绝。
        cache.active.clear();
        for(size_t k=0; k<nEdges; k++) {
            PoseOptEdge* e = cache.edges[k];
            if(e->level() != 0) continue;
            e->computeError();
            if(e->positiveDepth && std::isfinite(e->error()[0]) && std::isfinite(e->error()[1]))
                cache.active.push_back(e);
            else
                pFrame->mvbOutlier[cache.vnIndexEdge[k]] = true;
        }
        if(cache.active.size() < POSE_OPT_MIN_CORRESPONDENCES)
            return 0;
        for(int iter=0; iter<its[it]; iter++)
        {
            if(!cache.LevenbergIteration(iter))
                break;
        }

        nBad=0;
        for(size_t i=0; i<nEdges; i++)
        {
            PoseOptEdge* e = cache.edges[i];

            const size_t idx = cache.vnIndexEdge[i];

            if(pFrame->mvbOutlier[idx])
            {
                e->computeError();
            }

            const float chi2 = e->chi2();

            if (!e->positiveDepth || !(chi2 <= chi2Mono[it]))
            {
                pFrame->mvbOutlier[idx]=true;
                e->setLevel(1);
                nBad++;
            }
            else
            {
                pFrame->mvbOutlier[idx]=false;
                e->setLevel(0);
            }

            if(it==2)
                e->DetachRobustKernel();
        }
        if(nEdges<(size_t)POSE_OPT_MIN_EDGES)
            break;
    }

    // 恢复优化后的位姿并返回内点数量
    g2o::SE3Quat SE3quat_recov = cache.v->estimate();
    mcv::Mat pose = Converter::toCvMat(SE3quat_recov);
    pFrame->SetPose(pose);

    return nInitialCorrespondences-nBad;
}

static bool ReadLocalBAStopFlag(const bool* flag)
{
    return flag && *flag;
}

static bool ReadLocalBAStopFlag(const std::atomic<bool>* flag)
{
    return flag && flag->load(std::memory_order_relaxed);
}

template <typename StopFlagT>
static void LocalBundleAdjustmentImpl(KeyFrame *pKF, const StopFlagT* pbStopFlag, Map* pMap)
{
    auto isStopRequested = [pbStopFlag]() { return ReadLocalBAStopFlag(pbStopFlag); };

    // 局部关键帧：当前关键帧 + 共视最强的若干关键帧（顺序与 g2o 顶点插入顺序一致，不可改变）
    vector<KeyFrame*> vLocalKeyFrames;
    vLocalKeyFrames.reserve(LOCAL_BA_MAX_KFS + 1);

    vLocalKeyFrames.push_back(pKF);
    pKF->mnBALocalForKF = pKF->mnId;

    const vector<KeyFrame*> vNeighKFs = pKF->GetVectorCovisibleKeyFrames();
    // 限制局部BA窗口大小：只取共视最强的若干关键帧
    const int nMaxBAKFs = std::min((int)vNeighKFs.size(), LOCAL_BA_MAX_KFS);
    for(int i=0; i<nMaxBAKFs; i++)
    {
        KeyFrame* pKFi = vNeighKFs[i];
        pKFi->mnBALocalForKF = pKF->mnId;
        if(!pKFi->isBad())
            vLocalKeyFrames.push_back(pKFi);
    }

    // 在局部关键帧中看到的局部地图点
    vector<MapPoint*> vLocalMapPoints;
    vLocalMapPoints.reserve(vLocalKeyFrames.size() * 256);
    for(size_t k=0; k<vLocalKeyFrames.size(); k++)
    {
        vector<MapPoint*> vpMPs = vLocalKeyFrames[k]->GetMapPointMatches();
        for(vector<MapPoint*>::iterator vit=vpMPs.begin(), vend=vpMPs.end(); vit!=vend; vit++)
        {
            MapPoint* pMP = *vit;
            if(pMP)
                if(!pMP->isBad() && !pMP->mbFromLoadedMap)
                    if(pMP->mnBALocalForKF!=pKF->mnId)
                    {
                        vLocalMapPoints.push_back(pMP);
                        pMP->mnBALocalForKF=pKF->mnId;
                    }
        }
    }

    // 固定关键帧。看到局部地图点但不是局部关键帧的关键帧，统计各固定关键帧观测到的局部地图点数量，按观测关联权重筛选最强约束的固定帧，防止极端共视膨胀
    KeyFrameMap<int> fixedKFObsCount;
    for(size_t k=0; k<vLocalMapPoints.size(); k++)
    {
        vLocalMapPoints[k]->ForEachObservation([&](KeyFrame* pKFi, size_t) {
            if(pKFi && pKFi->mnBALocalForKF!=pKF->mnId)
            {
                if(!pKFi->isBad())
                    fixedKFObsCount[pKFi]++;
            }
        });
    }

    vector<KeyFrame*> vFixedCameras;
    if((int)fixedKFObsCount.size() <= LOCAL_BA_MAX_FIXED_KFS)
    {
        vFixedCameras.reserve(fixedKFObsCount.size());
        for(const auto& pair : fixedKFObsCount)
        {
            KeyFrame* pKFi = pair.first;
            pKFi->mnBAFixedForKF = pKF->mnId;
            vFixedCameras.push_back(pKFi);
        }
    }
    else
    {
        // 超过上限，选取观测局部点最多的前 LOCAL_BA_MAX_FIXED_KFS 个关键帧
        // 观测数降序、同观测数按 id 升序：选出的固定帧集合与加入 g2o 的顺序都与内存地址无关
        vector<pair<KeyFrame*, int>> vSortedFixed(fixedKFObsCount.begin(), fixedKFObsCount.end());
        std::sort(vSortedFixed.begin(), vSortedFixed.end(),
                  [](const pair<KeyFrame*, int>& a, const pair<KeyFrame*, int>& b){
                      if(a.second != b.second) return a.second > b.second;
                      return a.first->mnId < b.first->mnId;
                  });
        vSortedFixed.resize(LOCAL_BA_MAX_FIXED_KFS);
        vFixedCameras.reserve(LOCAL_BA_MAX_FIXED_KFS);
        for(const auto& pair : vSortedFixed)
        {
            KeyFrame* pKFi = pair.first;
            pKFi->mnBAFixedForKF = pKF->mnId;
            vFixedCameras.push_back(pKFi);
        }
    }

    // 线程局部求解器缓存，复用 g2o 对象以降低分配开销
    thread_local struct {
        g2o::SparseOptimizer optimizer;
        g2o::BlockSolver_6_3::LinearSolverType* linearSolver = nullptr;
        g2o::BlockSolver_6_3* solver_ptr = nullptr;
        g2o::OptimizationAlgorithmLevenberg* solver = nullptr;
    } cache;

    if (!cache.linearSolver) {
        cache.linearSolver = new g2o::LinearSolverEigen<g2o::BlockSolver_6_3::PoseMatrixType>();
        cache.solver_ptr = new g2o::BlockSolver_6_3(cache.linearSolver);
        cache.solver = new g2o::OptimizationAlgorithmLevenberg(cache.solver_ptr);
        cache.optimizer.setAlgorithm(cache.solver);
    }
    g2o::SparseOptimizer& optimizer = cache.optimizer;
    optimizer.clear();

    // 每阶段只调用一次 optimize(N)：g2o 在 iteration==0 时重建稀疏块结构并重置 λ，多次调用会重复该开销
    // 早停与外部中止放到 post-iteration 回调，通过 forceStopFlag 在下一轮开始前终止，λ 在迭代间延续
    bool bForceStop = false;
    optimizer.setForceStopFlag(&bForceStop);
    struct EarlyStopAction : public g2o::HyperGraphAction {
        g2o::SparseOptimizer* opt = nullptr;
        bool* pForceStop = nullptr;
        std::function<bool()> externalStop;
        double prevChi2 = 0.0;
        void reset() { prevChi2 = 0.0; }
        g2o::HyperGraphAction* operator()(const g2o::HyperGraph*, g2o::HyperGraphAction::Parameters* params) override {
            const int it = params ? static_cast<g2o::HyperGraphAction::ParametersIteration*>(params)->iteration : 0;
            const double curChi2 = opt->activeChi2();
            if(it > 0 && prevChi2 > 0.0) {
                const double relChange = std::abs(prevChi2 - curChi2) / prevChi2;
                if(relChange < LOCAL_BA_EARLY_STOP_REL_CHANGE)
                    *pForceStop = true;
            }
            prevChi2 = curChi2;
            if(externalStop())
                *pForceStop = true;
            return this;
        }
    } earlyStop;
    earlyStop.opt = &optimizer;
    earlyStop.pForceStop = &bForceStop;
    earlyStop.externalStop = isStopRequested;
    optimizer.addPostIterationAction(&earlyStop);
    struct ActionGuard {
        g2o::SparseOptimizer& o; g2o::HyperGraphAction* a;
        ~ActionGuard() { o.removePostIterationAction(a); o.setForceStopFlag(nullptr); }
    } actionGuard{optimizer, &earlyStop};

    // 窗口内（局部 + 固定）关键帧的最大 id：地图点顶点 id = mnId + maxKFid + 1
    unsigned long maxKFid = 0;
    for(size_t k=0; k<vLocalKeyFrames.size(); k++)
        if(vLocalKeyFrames[k]->mnId>maxKFid) maxKFid=vLocalKeyFrames[k]->mnId;
    for(size_t k=0; k<vFixedCameras.size(); k++)
        if(vFixedCameras[k]->mnId>maxKFid) maxKFid=vFixedCameras[k]->mnId;

    // 关键帧顶点按 mnId 索引，地图点顶点与 vLocalMapPoints 平行存放
    std::vector<g2o::VertexSE3Expmap*> vKFVertices(maxKFid + 1, nullptr);

    // 设置局部关键帧顶点
    for(size_t k=0; k<vLocalKeyFrames.size(); k++)
    {
        KeyFrame* pKFi = vLocalKeyFrames[k];
        g2o::VertexSE3Expmap * vSE3 = new g2o::VertexSE3Expmap();
        // 读取位姿
        float poseF[16];
        pKFi->GetPose(poseF);
        Eigen::Matrix<double,3,3> R;
        R << poseF[0], poseF[1], poseF[2],
             poseF[4], poseF[5], poseF[6],
             poseF[8], poseF[9], poseF[10];
        Eigen::Matrix<double,3,1> t(poseF[3], poseF[7], poseF[11]);
        vSE3->setEstimate(g2o::SE3Quat(R, t));
        vSE3->setId(pKFi->mnId);
        vSE3->setFixed(pKFi->IsOrigin());
        optimizer.addVertex(vSE3);
        vKFVertices[pKFi->mnId] = vSE3;
    }

    // 设置固定关键帧顶点
    for(size_t k=0; k<vFixedCameras.size(); k++)
    {
        KeyFrame* pKFi = vFixedCameras[k];
        g2o::VertexSE3Expmap * vSE3 = new g2o::VertexSE3Expmap();
        // 读取位姿
        float poseF[16];
        pKFi->GetPose(poseF);
        Eigen::Matrix<double,3,3> R;
        R << poseF[0], poseF[1], poseF[2],
             poseF[4], poseF[5], poseF[6],
             poseF[8], poseF[9], poseF[10];
        Eigen::Matrix<double,3,1> t(poseF[3], poseF[7], poseF[11]);
        vSE3->setEstimate(g2o::SE3Quat(R, t));
        vSE3->setId(pKFi->mnId);
        vSE3->setFixed(true);
        optimizer.addVertex(vSE3);
        vKFVertices[pKFi->mnId] = vSE3;
    }

    const size_t nReserve = vLocalMapPoints.size() * 5 + 16;

    vector<g2o::EdgeSE3ProjectXYZ*> vpEdgesMono;
    vpEdgesMono.reserve(nReserve);

    vector<KeyFrame*> vpEdgeKFMono;
    vpEdgeKFMono.reserve(nReserve);

    vector<MapPoint*> vpMapPointEdgeMono;
    vpMapPointEdgeMono.reserve(nReserve);

    std::vector<g2o::VertexSBAPointXYZ*> vPointVertices(vLocalMapPoints.size(), nullptr);

    const float thHuberMono = OPTIMIZER_HUBER_TH_2D; // Huber 核阈值

    for(size_t k=0; k<vLocalMapPoints.size(); k++)
    {
        MapPoint* pMP = vLocalMapPoints[k];
        g2o::VertexSBAPointXYZ* vPoint = new g2o::VertexSBAPointXYZ();
        mcv::Point3f p3f;
        pMP->GetWorldPos(p3f);
        vPoint->setEstimate(Converter::toVector3d(p3f));
        int id = pMP->mnId+maxKFid+1;
        vPoint->setId(id);
        vPoint->setMarginalized(true);
        optimizer.addVertex(vPoint);
        vPointVertices[k] = vPoint;

        // 设置边
        pMP->ForEachObservation([&](KeyFrame* pKFi, size_t featIdx) {
            if(pKFi && !pKFi->isBad())
            {
                // 不在窗口内的观测（固定帧被截断、或 id 更大的关键帧）直接跳过。
                // 不能按 mnId 回退到别的数组：id>maxKFid 的下标会落到地图点顶点上，把点顶点当相机顶点接到边上
                if(pKFi->mnId > maxKFid)
                    return;
                g2o::VertexSE3Expmap* v1 = vKFVertices[pKFi->mnId];
                if(!v1)
                    return;

                const mcv::KeyPoint &kpUn = pKFi->mvKeysUn[featIdx];
                Eigen::Matrix<double,2,1> obs;
                obs << kpUn.pt.x, kpUn.pt.y;

                g2o::EdgeSE3ProjectXYZ* e = new g2o::EdgeSE3ProjectXYZ();
                if(!e)
                    return;

                try {
                    e->setVertex(0, vPoint);
                    e->setVertex(1, v1);
                    e->setMeasurement(obs);
                    const float &invSigma2 = pKFi->mvInvLevelSigma2[kpUn.octave];
                    e->setInformation(Eigen::Matrix2d::Identity()*invSigma2);

                    g2o::RobustKernelHuber* rk = new g2o::RobustKernelHuber;
                    e->setRobustKernel(rk);
                    rk->setDelta(thHuberMono);

                    e->fx = pKFi->fx;
                    e->fy = pKFi->fy;
                    e->cx = pKFi->cx;
                    e->cy = pKFi->cy;

                    optimizer.addEdge(e);
                } catch (...) {
                    delete e;
                    return;
                }
                vpEdgesMono.push_back(e);
                vpEdgeKFMono.push_back(pKFi);
                vpMapPointEdgeMono.push_back(pMP);
            }
        });
    }

    if(isStopRequested())
        return;

    // 空优化保护：无有效顶点时跳过
    if(optimizer.vertices().empty())
        return;

    optimizer.initializeOptimization();
    if(optimizer.activeVertices().empty())
        return;

    // 带相对残差收敛早停准则（Early-Stopping，在 post-iteration 回调中判断）
    earlyStop.reset();
    bForceStop = false;
    optimizer.optimize(LOCAL_BA_ITERATIONS);

    bool bDoMore= true;

    if(isStopRequested())
        bDoMore = false;

    if(bDoMore)
    {

    // 检查内点观测
    for(size_t i=0, iend=vpEdgesMono.size(); i<iend;i++)
    {
        g2o::EdgeSE3ProjectXYZ* e = vpEdgesMono[i];
        MapPoint* pMP = vpMapPointEdgeMono[i];

        if(pMP->isBad())
            continue;

        if(e->chi2()>OPTIMIZER_CHI2_TH_2D || !e->isDepthPositive())
        {
            e->setLevel(1);
        }

        e->setRobustKernel(0);
    }

    // 在没有外点的情况下再次精细优化（带收敛早停）
    optimizer.initializeOptimization(0);
    if(optimizer.activeVertices().empty())
        return;

    earlyStop.reset();
    bForceStop = false;
    if(!isStopRequested())
        optimizer.optimize(LOCAL_BA_ITERATIONS);

    }

    vector<pair<KeyFrame*,MapPoint*> > vToErase;
    vToErase.reserve(vpEdgesMono.size());

    // 检查内点观测
    for(size_t i=0, iend=vpEdgesMono.size(); i<iend;i++)
    {
        g2o::EdgeSE3ProjectXYZ* e = vpEdgesMono[i];
        MapPoint* pMP = vpMapPointEdgeMono[i];

        if(!pMP || pMP->isBad())
            continue;

        if(e->chi2()>OPTIMIZER_CHI2_TH_2D || !e->isDepthPositive())
        {
            KeyFrame* pKFi = vpEdgeKFMono[i];
            if(pKFi && !pKFi->isBad())
                vToErase.push_back(make_pair(pKFi,pMP));
        }
    }

    // 获取地图互斥锁 (仅在快速写指针/坐标时持锁，写完立即释放)
    {
        unique_lock<mutex> lock(pMap->mMutexMapUpdate);

        if(!vToErase.empty())
        {
            for(size_t i=0;i<vToErase.size();i++)
            {
                KeyFrame* pKFi = vToErase[i].first;
                MapPoint* pMPi = vToErase[i].second;
                if(pKFi && !pKFi->isBad() && pMPi && !pMPi->isBad())
                {
                    pKFi->EraseMapPointMatch(pMPi);
                    pMPi->EraseObservation(pKFi);
                }
            }
        }

        // 关键帧
        for(size_t k=0; k<vLocalKeyFrames.size(); k++)
        {
            KeyFrame* pKFk = vLocalKeyFrames[k];
            if(!pKFk || pKFk->isBad())
                continue;
            g2o::VertexSE3Expmap* vSE3 = vKFVertices[pKFk->mnId];
            if(!vSE3)
                continue;
            g2o::SE3Quat SE3quat = vSE3->estimate();
            pKFk->SetPose(Converter::toCvMat(SE3quat));
        }

        // 地图点位置赋值
        for(size_t k=0; k<vLocalMapPoints.size(); k++)
        {
            MapPoint* pMP = vLocalMapPoints[k];
            if(!pMP || pMP->isBad())
                continue;
            g2o::VertexSBAPointXYZ* vPoint = vPointVertices[k];
            if(!vPoint)
                continue;
            pMP->SetWorldPos(Converter::toCvMat(vPoint->estimate()));
        }
    }

    // 在 mMutexMapUpdate 锁释放后，在锁外无锁更新地图点的法线和深度（消除主线程等待排队）
    for(size_t k=0; k<vLocalMapPoints.size(); k++)
    {
        MapPoint* pMP = vLocalMapPoints[k];
        if(pMP && !pMP->isBad())
            pMP->UpdateNormalAndDepth();
    }
}

void Optimizer::LocalBundleAdjustment(KeyFrame *pKF, bool* pbStopFlag, Map* pMap)
{
    LocalBundleAdjustmentImpl(pKF, pbStopFlag, pMap);
}

void Optimizer::LocalBundleAdjustment(KeyFrame *pKF, const std::atomic<bool>* pbStopFlag, Map* pMap)
{
    LocalBundleAdjustmentImpl(pKF, pbStopFlag, pMap);
}

void Optimizer::OptimizeEssentialGraph(Map* pMap, KeyFrame* pLoopKF, KeyFrame* pCurKF,
                                       const LoopClosing::KeyFrameAndPose &NonCorrectedSim3,
                                       const LoopClosing::KeyFrameAndPose &CorrectedSim3,
                                       const KeyFrameMap<KeyFrameSet> &LoopConnections)
{
    // 设置优化器
    g2o::SparseOptimizer optimizer;
    optimizer.setVerbose(false);
    g2o::BlockSolver_7_3::LinearSolverType * linearSolver =
           new g2o::LinearSolverEigen<g2o::BlockSolver_7_3::PoseMatrixType>();
    g2o::BlockSolver_7_3 * solver_ptr= new g2o::BlockSolver_7_3(linearSolver);
    g2o::OptimizationAlgorithmLevenberg* solver = new g2o::OptimizationAlgorithmLevenberg(solver_ptr);

    solver->setUserLambdaInit(1e-16);
    optimizer.setAlgorithm(solver);

    const vector<KeyFrame*> vpKFs = pMap->GetAllKeyFrames();
    const vector<MapPoint*> vpMPs = pMap->GetAllMapPoints();

    const unsigned int nMaxKFid = pMap->GetMaxKFid();

    vector<g2o::Sim3,Eigen::aligned_allocator<g2o::Sim3> > vScw(nMaxKFid+1);
    vector<g2o::Sim3,Eigen::aligned_allocator<g2o::Sim3> > vCorrectedSwc(nMaxKFid+1);
    vector<g2o::VertexSim3Expmap*> vpVertices(nMaxKFid+1, nullptr); // 初始化为nullptr

    const int minFeat = OPTIMIZER_ESSENTIAL_GRAPH_MIN_FEAT;

    // 设置关键帧顶点
    for(size_t i=0, iend=vpKFs.size(); i<iend;i++)
    {
        KeyFrame* pKF = vpKFs[i];
        if(pKF->isBad())
            continue;
        g2o::VertexSim3Expmap* VSim3 = new g2o::VertexSim3Expmap();

        const int nIDi = pKF->mnId;

        // 检查ID是否在有效范围内
        if(nIDi > nMaxKFid)
        {
            delete VSim3;
            continue;
        }

        LoopClosing::KeyFrameAndPose::const_iterator it = CorrectedSim3.find(pKF);

        if(it!=CorrectedSim3.end())
        {
            vScw[nIDi] = it->second;
            VSim3->setEstimate(it->second);
        }
        else
        {
            Eigen::Matrix<double,3,3> Rcw = Converter::toMatrix3d(pKF->GetRotation());
            Eigen::Matrix<double,3,1> tcw = Converter::toVector3d(pKF->GetTranslation());
            g2o::Sim3 Siw(Rcw,tcw,1.0);
            vScw[nIDi] = Siw;
            VSim3->setEstimate(Siw);
        }

        if(pKF==pLoopKF)
            VSim3->setFixed(true);

        VSim3->setId(nIDi);
        VSim3->setMarginalized(false);
        VSim3->_fix_scale = false;

        optimizer.addVertex(VSim3);

        vpVertices[nIDi]=VSim3;
    }

    set<pair<long unsigned int,long unsigned int> > sInsertedEdges;

    const Eigen::Matrix<double,7,7> matLambda = Eigen::Matrix<double,7,7>::Identity();

    // 设置闭环边
    for(KeyFrameMap<KeyFrameSet>::const_iterator mit = LoopConnections.begin(), mend=LoopConnections.end(); mit!=mend; mit++)
    {
        KeyFrame* pKF = mit->first;
        // 空指针与 isBad 检查，防止访问已删除的 KeyFrame
        if(!pKF || pKF->isBad())
            continue;

        const long unsigned int nIDi = pKF->mnId;
        const KeyFrameSet &spConnections = mit->second;

        // 边界检查
        if(nIDi > nMaxKFid)
        {
            continue;
        }

        const g2o::Sim3 Siw = vScw[nIDi];
        const g2o::Sim3 Swi = Siw.inverse();

        for(KeyFrameSet::const_iterator sit=spConnections.begin(), send=spConnections.end(); sit!=send; sit++)
        {
            KeyFrame* pKFj = *sit;
            // 检查KeyFrame指针是否有效
            if(!pKFj || pKFj->isBad())
                continue;

            const long unsigned int nIDj = pKFj->mnId;

            // 使用 pKFj 代替 *sit
            if((nIDi!=pCurKF->mnId || nIDj!=pLoopKF->mnId) && pKF->GetWeight(pKFj)<minFeat)
                continue;

            // 边界检查
            if(nIDj > nMaxKFid)
            {
                continue;
            }

            const g2o::Sim3 Sjw = vScw[nIDj];
            const g2o::Sim3 Sji = Sjw * Swi;

            // vpVertices 数组直查（建顶点时已登记）
            g2o::OptimizableGraph::Vertex* vj = vpVertices[nIDj];
            g2o::OptimizableGraph::Vertex* vi = vpVertices[nIDi];

            // 只有当两个顶点都存在时才创建 Edge
            if(!vj || !vi)
            {
                continue;
            }

            g2o::EdgeSim3* e = new g2o::EdgeSim3();
            if(!e)
            {
                // 内存分配失败
                continue;
            }

            try {
                e->setVertex(1, vj);
                e->setVertex(0, vi);
                e->setMeasurement(Sji);
                e->information() = matLambda;

                optimizer.addEdge(e);
                sInsertedEdges.insert(make_pair(min(nIDi,nIDj),max(nIDi,nIDj)));
            } catch (...) {
                // 如果发生任何异常，清理资源
                delete e;
                continue;
            }
        }
    }

    // 设置普通边
    for(size_t i=0, iend=vpKFs.size(); i<iend; i++)
    {
        KeyFrame* pKF = vpKFs[i];
        // 空指针与 isBad 检查，防止访问已删除的 KeyFrame
        if(!pKF || pKF->isBad())
            continue;

        const int nIDi = pKF->mnId;

        // 边界检查
        if(nIDi > nMaxKFid)
        {
            continue;
        }

        g2o::Sim3 Swi;

        LoopClosing::KeyFrameAndPose::const_iterator iti = NonCorrectedSim3.find(pKF);

        if(iti!=NonCorrectedSim3.end())
            Swi = (iti->second).inverse();
        else
            Swi = vScw[nIDi].inverse();

        KeyFrame* pParentKF = pKF->GetParent();

        // 生成树边
        if(pParentKF)
        {
            int nIDj = pParentKF->mnId;

            // 边界检查
            if(nIDj > nMaxKFid)
            {
                continue;
            }

            g2o::Sim3 Sjw;

            LoopClosing::KeyFrameAndPose::const_iterator itj = NonCorrectedSim3.find(pParentKF);

            if(itj!=NonCorrectedSim3.end())
                Sjw = itj->second;
            else
                Sjw = vScw[nIDj];

            g2o::Sim3 Sji = Sjw * Swi;

            // vpVertices 数组直查（建顶点时已登记）
            g2o::OptimizableGraph::Vertex* vj = vpVertices[nIDj];
            g2o::OptimizableGraph::Vertex* vi = vpVertices[nIDi];

            if(vj && vi)
            {
                g2o::EdgeSim3* e = new g2o::EdgeSim3();
                if(!e)
                {
                    // 内存分配失败
                    continue;
                }

                try {
                    e->setVertex(1, vj);
                    e->setVertex(0, vi);
                    e->setMeasurement(Sji);
                    e->information() = matLambda;

                    optimizer.addEdge(e);
                } catch (...) {
                    // 如果发生任何异常，清理资源
                    delete e;
                    continue;
                }
            }
        }

        // 闭环边
        const KeyFrameSet sLoopEdges = pKF->GetLoopEdges();
        for(KeyFrameSet::const_iterator sit=sLoopEdges.begin(), send=sLoopEdges.end(); sit!=send; sit++)
        {
            KeyFrame* pLKF = *sit;
            // 空指针与 isBad 检查，防止访问已删除的 KeyFrame
            if(!pLKF || pLKF->isBad())
                continue;

            if(pLKF->mnId<pKF->mnId)
            {
                // 边界检查
                if(pLKF->mnId > nMaxKFid)
                {
                    continue;
                }

                g2o::Sim3 Slw;

                LoopClosing::KeyFrameAndPose::const_iterator itl = NonCorrectedSim3.find(pLKF);

                if(itl!=NonCorrectedSim3.end())
                    Slw = itl->second;
                else
                    Slw = vScw[pLKF->mnId];

                g2o::Sim3 Sli = Slw * Swi;

                g2o::OptimizableGraph::Vertex* vl = vpVertices[pLKF->mnId];
                g2o::OptimizableGraph::Vertex* vi = vpVertices[nIDi];

                if(vl && vi)
                {
                    g2o::EdgeSim3* el = new g2o::EdgeSim3();
                    if(!el)
                    {
                        // 内存分配失败
                        continue;
                    }

                    try {
                        el->setVertex(1, vl);
                        el->setVertex(0, vi);
                        el->setMeasurement(Sli);
                        el->information() = matLambda;

                        optimizer.addEdge(el);
                    } catch (...) {
                        // 如果发生任何异常，清理资源
                        delete el;
                        continue;
                    }
                }
            }
        }

        // 共视图边
        const vector<KeyFrame*> vpConnectedKFs = pKF->GetCovisiblesByWeight(minFeat);
        for(vector<KeyFrame*>::const_iterator vit=vpConnectedKFs.begin(); vit!=vpConnectedKFs.end(); vit++)
        {
            KeyFrame* pKFn = *vit;
            if(pKFn && pKFn!=pParentKF && !pKF->hasChild(pKFn) && !sLoopEdges.count(pKFn))
            {
                if(!pKFn->isBad() && pKFn->mnId<pKF->mnId)
                {
                    if(sInsertedEdges.count(make_pair(min(pKF->mnId,pKFn->mnId),max(pKF->mnId,pKFn->mnId))))
                        continue;

                    // 边界检查
                    if(pKFn->mnId > nMaxKFid)
                    {
                        continue;
                    }

                    g2o::Sim3 Snw;

                    LoopClosing::KeyFrameAndPose::const_iterator itn = NonCorrectedSim3.find(pKFn);

                    if(itn!=NonCorrectedSim3.end())
                        Snw = itn->second;
                    else
                        Snw = vScw[pKFn->mnId];

                    g2o::Sim3 Sni = Snw * Swi;

                    g2o::OptimizableGraph::Vertex* vn = vpVertices[pKFn->mnId];
                    g2o::OptimizableGraph::Vertex* vi = vpVertices[nIDi];

                    if(vn && vi)
                    {
                        g2o::EdgeSim3* en = new g2o::EdgeSim3();
                        if(!en)
                        {
                            // 内存分配失败
                            continue;
                        }

                        try {
                            en->setVertex(1, vn);
                            en->setVertex(0, vi);
                            en->setMeasurement(Sni);
                            en->information() = matLambda;

                            optimizer.addEdge(en);
                        } catch (...) {
                            // 如果发生任何异常，清理资源
                            delete en;
                            continue;
                        }
                    }
                }
            }
        }
    }

    optimizer.initializeOptimization();
    if(optimizer.activeVertices().empty())
        return;
    optimizer.optimize(ESSENTIAL_GRAPH_BA_ITERS);

    // 写回位姿与点坐标时持地图更新锁：否则跟踪线程会在同一帧内看到一半已校正、一半未校正的地图（与上游 ORB-SLAM2 一致）。
    // 法向/深度更新不依赖一致性快照，放到锁外执行
    unique_lock<mutex> lockMap(pMap->mMutexMapUpdate);
    vector<MapPoint*> vpUpdated;
    vpUpdated.reserve(vpMPs.size());

    // SE3 位姿恢复
    for(size_t i=0;i<vpKFs.size();i++)
    {
        KeyFrame* pKFi = vpKFs[i];
        if(!pKFi || pKFi->isBad()) continue;

        const int nIDi = pKFi->mnId;
        if(nIDi < 0 || nIDi > (int)nMaxKFid) continue;

        g2o::VertexSim3Expmap* VSim3 = (nIDi >= 0 && (size_t)nIDi < vpVertices.size()) ? vpVertices[nIDi] : nullptr;
        if(!VSim3) continue;

        g2o::Sim3 CorrectedSiw =  VSim3->estimate();
        vCorrectedSwc[nIDi]=CorrectedSiw.inverse();
        Eigen::Matrix3d eigR = CorrectedSiw.rotation().toRotationMatrix();
        Eigen::Vector3d eigt = CorrectedSiw.translation();
        double s = CorrectedSiw.scale();

        if(std::abs(s) < 1e-10) continue;
        eigt *=(1./s); //[R t/s;0 1]
        mcv::Mat Tiw = Converter::toCvSE3(eigR,eigt);
        pKFi->SetPose(Tiw);
    }

    // 校正点。变换到"未优化"的参考关键帧位姿，然后用优化后的位姿变换回来
    for(size_t i=0, iend=vpMPs.size(); i<iend; i++)
    {
        MapPoint* pMP = vpMPs[i];
        if(!pMP || pMP->isBad()) continue;

        int nIDr;
        if(pMP->mnCorrectedByKF==pCurKF->mnId)
        {
            nIDr = pMP->mnCorrectedReference;
        }
        else
        {
            KeyFrame* pRefKF = pMP->GetReferenceKeyFrame();
            if(!pRefKF || pRefKF->isBad()) continue;
            nIDr = pRefKF->mnId;
        }

        if(nIDr < 0 || nIDr > (int)nMaxKFid) continue;

        g2o::Sim3 Srw = vScw[nIDr];
        g2o::Sim3 correctedSwr = vCorrectedSwc[nIDr];

        mcv::Mat P3Dw = pMP->GetWorldPos();
        if(P3Dw.empty()) continue;

        Eigen::Matrix<double,3,1> eigP3Dw = Converter::toVector3d(P3Dw);
        Eigen::Matrix<double,3,1> eigCorrectedP3Dw = correctedSwr.map(Srw.map(eigP3Dw));

        mcv::Mat cvCorrectedP3Dw = Converter::toCvMat(eigCorrectedP3Dw);

        pMP->SetWorldPos(cvCorrectedP3Dw);
        vpUpdated.push_back(pMP);
    }
    lockMap.unlock();

    for(MapPoint* pMP : vpUpdated)
    {
        if(pMP && !pMP->isBad())
            pMP->UpdateNormalAndDepth();
    }
}

int Optimizer::OptimizeSim3(KeyFrame *pKF1, KeyFrame *pKF2, vector<MapPoint *> &vpMatches1, g2o::Sim3 &g2oS12, const float th2)
{
    g2o::SparseOptimizer optimizer;
    g2o::BlockSolverX::LinearSolverType * linearSolver;

    linearSolver = new g2o::LinearSolverDense<g2o::BlockSolverX::PoseMatrixType>();

    g2o::BlockSolverX * solver_ptr = new g2o::BlockSolverX(linearSolver);

    g2o::OptimizationAlgorithmLevenberg* solver = new g2o::OptimizationAlgorithmLevenberg(solver_ptr);
    optimizer.setAlgorithm(solver);

    // 内参矩阵
    const mcv::Mat &K1 = pKF1->mK;
    const mcv::Mat &K2 = pKF2->mK;

    // 相机位姿
    float R1w[9], t1w[3], R2w[9], t2w[3];
    pKF1->GetRotation(R1w);
    pKF1->GetTranslation(t1w);
    pKF2->GetRotation(R2w);
    pKF2->GetTranslation(t2w);

    // 设置 Sim3 顶点
    g2o::VertexSim3Expmap * vSim3 = new g2o::VertexSim3Expmap();
    vSim3->_fix_scale=false;
    vSim3->setEstimate(g2oS12);
    vSim3->setId(0);
    vSim3->setFixed(false);
    vSim3->_principle_point1[0] = K1.at<float>(0,2);
    vSim3->_principle_point1[1] = K1.at<float>(1,2);
    vSim3->_focal_length1[0] = K1.at<float>(0,0);
    vSim3->_focal_length1[1] = K1.at<float>(1,1);
    vSim3->_principle_point2[0] = K2.at<float>(0,2);
    vSim3->_principle_point2[1] = K2.at<float>(1,2);
    vSim3->_focal_length2[0] = K2.at<float>(0,0);
    vSim3->_focal_length2[1] = K2.at<float>(1,1);
    optimizer.addVertex(vSim3);

    // 设置地图点顶点
    const int N = vpMatches1.size();
    const vector<MapPoint*> vpMapPoints1 = pKF1->GetMapPointMatches();
    vector<g2o::EdgeSim3ProjectXYZ*> vpEdges12;
    vector<g2o::EdgeInverseSim3ProjectXYZ*> vpEdges21;
    vector<size_t> vnIndexEdge;

    vnIndexEdge.reserve(2*N);
    vpEdges12.reserve(2*N);
    vpEdges21.reserve(2*N);

    const float deltaHuber = sqrt(th2);

    int nCorrespondences = 0;

    for(int i=0; i<N; i++)
    {
        if(!vpMatches1[i])
            continue;

        MapPoint* pMP1 = vpMapPoints1[i];
        MapPoint* pMP2 = vpMatches1[i];

        const int id1 = 2*i+1;
        const int id2 = 2*(i+1);

        const int i2 = pMP2->GetIndexInKeyFrame(pKF2);

        g2o::VertexSBAPointXYZ* vPoint1 = nullptr;
        g2o::VertexSBAPointXYZ* vPoint2 = nullptr;

        if(pMP1 && pMP2)
        {
            if(!pMP1->isBad() && !pMP2->isBad() && i2>=0)
            {
                // 读取世界坐标并做 R*t 变换
                mcv::Point3f p3w1;
                pMP1->GetWorldPos(p3w1);
                const float R1w00=R1w[0], R1w01=R1w[1], R1w02=R1w[2];
                const float R1w10=R1w[3], R1w11=R1w[4], R1w12=R1w[5];
                const float R1w20=R1w[6], R1w21=R1w[7], R1w22=R1w[8];
                const float t1w0=t1w[0], t1w1=t1w[1], t1w2=t1w[2];
                vPoint1 = new g2o::VertexSBAPointXYZ();
                vPoint1->setEstimate(Eigen::Vector3d(
                    R1w00*p3w1.x + R1w01*p3w1.y + R1w02*p3w1.z + t1w0,
                    R1w10*p3w1.x + R1w11*p3w1.y + R1w12*p3w1.z + t1w1,
                    R1w20*p3w1.x + R1w21*p3w1.y + R1w22*p3w1.z + t1w2));
                vPoint1->setId(id1);
                vPoint1->setFixed(true);
                optimizer.addVertex(vPoint1);

                mcv::Point3f p3w2;
                pMP2->GetWorldPos(p3w2);
                const float R2w00=R2w[0], R2w01=R2w[1], R2w02=R2w[2];
                const float R2w10=R2w[3], R2w11=R2w[4], R2w12=R2w[5];
                const float R2w20=R2w[6], R2w21=R2w[7], R2w22=R2w[8];
                const float t2w0=t2w[0], t2w1=t2w[1], t2w2=t2w[2];
                vPoint2 = new g2o::VertexSBAPointXYZ();
                vPoint2->setEstimate(Eigen::Vector3d(
                    R2w00*p3w2.x + R2w01*p3w2.y + R2w02*p3w2.z + t2w0,
                    R2w10*p3w2.x + R2w11*p3w2.y + R2w12*p3w2.z + t2w1,
                    R2w20*p3w2.x + R2w21*p3w2.y + R2w22*p3w2.z + t2w2));
                vPoint2->setId(id2);
                vPoint2->setFixed(true);
                optimizer.addVertex(vPoint2);
            }
            else
                continue;
        }
        else
            continue;

        nCorrespondences++;

        // 设置边 x1 = S12*X2
        Eigen::Matrix<double,2,1> obs1;
        const mcv::KeyPoint &kpUn1 = pKF1->mvKeysUn[i];
        obs1 << kpUn1.pt.x, kpUn1.pt.y;

        // 直接使用上一段刚创建并登记的顶点指针（vPoint1/vPoint2/vSim3）
        g2o::OptimizableGraph::Vertex* v0_id2 = static_cast<g2o::OptimizableGraph::Vertex*>(vPoint2);
        g2o::OptimizableGraph::Vertex* v1_id0 = static_cast<g2o::OptimizableGraph::Vertex*>(vSim3);
        g2o::OptimizableGraph::Vertex* v0_id1 = static_cast<g2o::OptimizableGraph::Vertex*>(vPoint1);

        // 只有当所有必要的顶点都存在时才创建和添加 Edge
        if(!v0_id2 || !v1_id0 || !v0_id1)
        {
            continue;
        }

        g2o::EdgeSim3ProjectXYZ* e12 = new g2o::EdgeSim3ProjectXYZ();
        if(!e12)
        {
            continue;
        }

        try {
            e12->setVertex(0, v0_id2);
            e12->setVertex(1, v1_id0);
            e12->setMeasurement(obs1);
            const float &invSigmaSquare1 = pKF1->mvInvLevelSigma2[kpUn1.octave];
            e12->setInformation(Eigen::Matrix2d::Identity()*invSigmaSquare1);

            g2o::RobustKernelHuber* rk1 = new g2o::RobustKernelHuber;
            e12->setRobustKernel(rk1);
            rk1->setDelta(deltaHuber);
            optimizer.addEdge(e12);
        } catch (...) {
            delete e12;
            continue;
        }

        // 设置边 x2 = S21*X1
        Eigen::Matrix<double,2,1> obs2;
        const mcv::KeyPoint &kpUn2 = pKF2->mvKeysUn[i2];
        obs2 << kpUn2.pt.x, kpUn2.pt.y;

        g2o::EdgeInverseSim3ProjectXYZ* e21 = new g2o::EdgeInverseSim3ProjectXYZ();
        if(!e21)
        {
            // e21 分配失败：e12 已由优化器接管，跳过本对观测
            continue;
        }

        try {
            e21->setVertex(0, v0_id1);
            e21->setVertex(1, v1_id0);
            e21->setMeasurement(obs2);
            float invSigmaSquare2 = pKF2->mvInvLevelSigma2[kpUn2.octave];
            e21->setInformation(Eigen::Matrix2d::Identity()*invSigmaSquare2);

            g2o::RobustKernelHuber* rk2 = new g2o::RobustKernelHuber;
            e21->setRobustKernel(rk2);
            rk2->setDelta(deltaHuber);
            optimizer.addEdge(e21);
        } catch (...) {
            delete e21;
            // e12 已加入优化器，无需删除
            continue;
        }

        vpEdges12.push_back(e12);
        vpEdges21.push_back(e21);
        vnIndexEdge.push_back(i);
    }

    optimizer.initializeOptimization();
    if(optimizer.activeVertices().empty())
        return 0;
    optimizer.optimize(SIM3_OPT_ITERS);

    // 检查内点
    int nBad=0;
    for(size_t i=0; i<vpEdges12.size();i++)
    {
        g2o::EdgeSim3ProjectXYZ* e12 = vpEdges12[i];
        g2o::EdgeInverseSim3ProjectXYZ* e21 = vpEdges21[i];
        if(!e12 || !e21)
            continue;

        if(e12->chi2()>th2 || e21->chi2()>th2)
        {
            size_t idx = vnIndexEdge[i];
            vpMatches1[idx]=nullptr;
            optimizer.removeEdge(e12);
            optimizer.removeEdge(e21);
            vpEdges12[i]=nullptr;
            vpEdges21[i]=nullptr;
            nBad++;
        }
    }

    int nMoreIterations;
    if(nBad>0)
        nMoreIterations=SIM3_OPT_EXTRA_ITERS;
    else
        nMoreIterations=SIM3_OPT_ITERS;

    if(nCorrespondences-nBad<SIM3_OPT_MIN_INLIERS)
        return 0;

    // 仅使用内点再次优化
    optimizer.initializeOptimization();
    if(optimizer.activeVertices().empty())
        return 0;
    optimizer.optimize(nMoreIterations);

    int nIn = 0;
    for(size_t i=0; i<vpEdges12.size();i++)
    {
        g2o::EdgeSim3ProjectXYZ* e12 = vpEdges12[i];
        g2o::EdgeInverseSim3ProjectXYZ* e21 = vpEdges21[i];
        if(!e12 || !e21)
            continue;

        if(e12->chi2()>th2 || e21->chi2()>th2)
        {
            size_t idx = vnIndexEdge[i];
            vpMatches1[idx]=nullptr;
        }
        else
            nIn++;
    }

    // 恢复优化后的 Sim3
    g2o::VertexSim3Expmap* vSim3_recov = static_cast<g2o::VertexSim3Expmap*>(optimizer.vertex(0));
    g2oS12= vSim3_recov->estimate();

    return nIn;
}

} // namespace ORB_SLAM2