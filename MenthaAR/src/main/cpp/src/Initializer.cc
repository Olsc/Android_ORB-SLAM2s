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
#include "Initializer.h"
#include "Optimizer.h"
#include "ORBmatcher.h"
#include "Converter.h"
#include "Random.h"

#include <limits>
#include <thread>

namespace ORB_SLAM2
{

Initializer::Initializer(const Frame &ReferenceFrame, float sigma, int iterations)
{
    mK = ReferenceFrame.mK.clone();

    mvKeys1 = ReferenceFrame.mvKeysUn;

    mSigma = sigma;
    mSigma2 = sigma*sigma;
    mMaxIterations = iterations;
}

bool Initializer::Initialize(const Frame &CurrentFrame, const vector<int> &vMatches12, mcv::Mat &R21, mcv::Mat &t21,
                             vector<mcv::Point3f> &vP3D, vector<bool> &vbTriangulated)
{
    // 填充包含当前关键点和参考帧匹配的结构
    // 参考帧：1，当前帧：2
    mvKeys2 = CurrentFrame.mvKeysUn;

    mvMatches12.clear();
    mvMatches12.reserve(mvKeys2.size());
    if (vMatches12.size() != mvKeys1.size() || mMaxIterations < 1) return false;
    mvbMatched1.resize(mvKeys1.size());
    for(size_t i=0, iend=vMatches12.size();i<iend; i++)
    {
        if(vMatches12[i]>=0)
        {
            if (size_t(vMatches12[i]) >= mvKeys2.size()) return false;
            mvMatches12.push_back(make_pair(i,vMatches12[i]));
            mvbMatched1[i]=true;
        }
        else
            mvbMatched1[i]=false;
    }

    const int N = mvMatches12.size();
    if (N < INITIALIZER_RANSAC_MIN_SET) return false;

    // 最小集选择的索引
    vector<size_t> vAllIndices;
    vAllIndices.reserve(N);

    for(int i=0; i<N; i++)
    {
        vAllIndices.push_back(i);
    }

    // 生成每次迭代的最小样本集（交换-恢复抽样）
    mvSets = vector< vector<size_t> >(mMaxIterations,vector<size_t>(INITIALIZER_RANSAC_MIN_SET,0));

    LCG lcg(0);

    for(int it=0; it<mMaxIterations; it++)
        SampleWithoutReplacement(lcg, vAllIndices, INITIALIZER_RANSAC_MIN_SET, mvSets[it].data());

    // 预计算两帧归一化坐标，供单应与基础矩阵并行求解读取
    if (!Normalize(mvKeys1, mvPn1, mT1) || !Normalize(mvKeys2, mvPn2, mT2)) return false;

    // 依次计算单应性矩阵和基础矩阵（两者只读共享的采样集，互不依赖）
    vector<bool> vbMatchesInliersH, vbMatchesInliersF;
    float SH, SF;
    mcv::Mat H, F;

    FindHomography(vbMatchesInliersH, SH, H);
    FindFundamental(vbMatchesInliersF, SF, F);

    // 计算得分比率
    const float total = SH + SF;
    if (!(total > 0.f) || !std::isfinite(total)) return false;
    float RH = SH/total;

    // Both models are already scored. Require each reconstruction to pass its
    // own ambiguity, support, reprojection and parallax tests.
    const auto tryH = [&]() {
        return SH > 0 && !H.empty() && ReconstructH(vbMatchesInliersH,H,mK,R21,t21,
            vP3D,vbTriangulated,INITIALIZER_MIN_PARALLAX,INITIALIZER_MIN_TRIANGULATED);
    };
    const auto tryF = [&]() {
        return SF > 0 && !F.empty() && ReconstructF(vbMatchesInliersF,F,mK,R21,t21,
            vP3D,vbTriangulated,INITIALIZER_MIN_PARALLAX,INITIALIZER_MIN_TRIANGULATED);
    };
    return RH > INITIALIZER_H_SCORE_RATIO ? (tryH() || tryF()) : (tryF() || tryH());
}

void Initializer::FindHomography(vector<bool> &vbMatchesInliers, float &score, mcv::Mat &H21)
{
    const int N = mvMatches12.size();

    // 归一化坐标（Initialize 中已算好，两线程共享只读）
    const vector<mcv::Point2f>& vPn1 = mvPn1;
    const vector<mcv::Point2f>& vPn2 = mvPn2;
    const mcv::Mat& T1 = mT1;
    mcv::Mat T2inv = mT2.inv();

    // 最佳结果变量
    score = 0.0;
    vbMatchesInliers = vector<bool>(N,false);

    // 迭代变量
    vector<mcv::Point2f> vPn1i(INITIALIZER_RANSAC_MIN_SET);
    vector<mcv::Point2f> vPn2i(INITIALIZER_RANSAC_MIN_SET);
    mcv::Mat H21i, H12i;
    vector<bool> vbCurrentInliers(N,false);
    float currentScore;

    // Update the sampling budget only when the selected model changes.
    const double ransacProb = INITIALIZER_RANSAC_PROB;
    const int minSetSize = INITIALIZER_RANSAC_MIN_SET;
    int budget = mMaxIterations;

    // 执行所有 RANSAC 迭代并保存得分最高的解
    for(int it=0; it<mMaxIterations; it++)
    {
        // 选择最小集
        for(size_t j=0; j<INITIALIZER_RANSAC_MIN_SET; j++)
        {
            int idx = mvSets[it][j];

            vPn1i[j] = vPn1[mvMatches12[idx].first];
            vPn2i[j] = vPn2[mvMatches12[idx].second];
        }

        mcv::Mat Hn = ComputeH21(vPn1i,vPn2i);
        H21i = T2inv*Hn*T1;
        H12i = H21i.inv();

        int nCurrentInliers = 0;
        currentScore = CheckHomography(H21i, H12i, vbCurrentInliers, mSigma, nCurrentInliers);

        if(currentScore>score)
        {
            H21 = H21i.clone();
            vbMatchesInliers.swap(vbCurrentInliers);
            score = currentScore;
            budget = RansacBudget(N, nCurrentInliers, minSetSize, ransacProb,
                                  mMaxIterations, INITIALIZER_ADAPTIVE_SAFETY_FACTOR);
        }
        if (it >= INITIALIZER_ADAPTIVE_START_ITER && it+1 >= budget) break;
    }
}

void Initializer::FindFundamental(vector<bool> &vbMatchesInliers, float &score, mcv::Mat &F21)
{
    // 传入的 vbMatchesInliers 是空向量
    const int N = mvMatches12.size();

    // 归一化坐标（Initialize 中已算好，两线程共享只读）
    const vector<mcv::Point2f>& vPn1 = mvPn1;
    const vector<mcv::Point2f>& vPn2 = mvPn2;
    const mcv::Mat& T1 = mT1;
    mcv::Mat T2t = mT2.t();

    // 最佳结果变量
    score = 0.0;
    vbMatchesInliers = vector<bool>(N,false);

    // 迭代变量
    vector<mcv::Point2f> vPn1i(INITIALIZER_RANSAC_MIN_SET);
    vector<mcv::Point2f> vPn2i(INITIALIZER_RANSAC_MIN_SET);
    mcv::Mat F21i;
    vector<bool> vbCurrentInliers(N,false);
    float currentScore;

    // 自适应提前终止（同 FindHomography，置信度不变）
    const double ransacProb = INITIALIZER_RANSAC_PROB;
    const int minSetSize = INITIALIZER_RANSAC_MIN_SET;
    int budget = mMaxIterations;

    // 执行所有 RANSAC 迭代并保存得分最高的解
    for(int it=0; it<mMaxIterations; it++)
    {
        // 选择最小集
        for(size_t j=0; j<INITIALIZER_RANSAC_MIN_SET; j++)
        {
            int idx = mvSets[it][j];

            vPn1i[j] = vPn1[mvMatches12[idx].first];
            vPn2i[j] = vPn2[mvMatches12[idx].second];
        }

        mcv::Mat Fn = ComputeF21(vPn1i,vPn2i);

        F21i = T2t*Fn*T1;

        int nCurrentInliers = 0;
        currentScore = CheckFundamental(F21i, vbCurrentInliers, mSigma, nCurrentInliers);

        if(currentScore>score)
        {
            F21 = F21i.clone();
            vbMatchesInliers.swap(vbCurrentInliers);
            score = currentScore;
            budget = RansacBudget(N, nCurrentInliers, minSetSize, ransacProb,
                                  mMaxIterations, INITIALIZER_ADAPTIVE_SAFETY_FACTOR);
        }
        if (it >= INITIALIZER_ADAPTIVE_START_ITER && it+1 >= budget) break;
    }
}

mcv::Mat Initializer::ComputeH21(const vector<mcv::Point2f> &vP1, const vector<mcv::Point2f> &vP2)
{
    const int N = vP1.size();

    mcv::Mat A(2*N, 9, MCV_32F);

    for(int i=0; i<N; i++)
    {
        const float u1 = vP1[i].x;
        const float v1 = vP1[i].y;
        const float u2 = vP2[i].x;
        const float v2 = vP2[i].y;

        A.at<float>(2*i,0) = 0.0f;
        A.at<float>(2*i,1) = 0.0f;
        A.at<float>(2*i,2) = 0.0f;
        A.at<float>(2*i,3) = -u1;
        A.at<float>(2*i,4) = -v1;
        A.at<float>(2*i,5) = -1.0f;
        A.at<float>(2*i,6) = v2*u1;
        A.at<float>(2*i,7) = v2*v1;
        A.at<float>(2*i,8) = v2;

        A.at<float>(2*i+1,0) = u1;
        A.at<float>(2*i+1,1) = v1;
        A.at<float>(2*i+1,2) = 1.0f;
        A.at<float>(2*i+1,3) = 0.0f;
        A.at<float>(2*i+1,4) = 0.0f;
        A.at<float>(2*i+1,5) = 0.0f;
        A.at<float>(2*i+1,6) = -u2*u1;
        A.at<float>(2*i+1,7) = -u2*v1;
        A.at<float>(2*i+1,8) = -u2;
    }

    mcv::Mat u, w, vt;
    // vt 已是完整 9x9，无需 FULL_UV
    mcv::SVD::compute(A, w, u, vt, mcv::SVD::MODIFY_A);

    return vt.row(8).reshape(0, 3).clone();
}

mcv::Mat Initializer::ComputeF21(const vector<mcv::Point2f> &vP1,const vector<mcv::Point2f> &vP2)
{
    const int N = vP1.size();

    mcv::Mat A(N, 9, MCV_32F);

    for(int i=0; i<N; i++)
    {
        const float u1 = vP1[i].x;
        const float v1 = vP1[i].y;
        const float u2 = vP2[i].x;
        const float v2 = vP2[i].y;

        A.at<float>(i,0) = u2*u1;
        A.at<float>(i,1) = u2*v1;
        A.at<float>(i,2) = u2;
        A.at<float>(i,3) = v2*u1;
        A.at<float>(i,4) = v2*v1;
        A.at<float>(i,5) = v2;
        A.at<float>(i,6) = u1;
        A.at<float>(i,7) = v1;
        A.at<float>(i,8) = 1.0f;
    }

    mcv::Mat u, w, vt;
    mcv::SVD::compute(A, w, u, vt, mcv::SVD::MODIFY_A | mcv::SVD::FULL_UV);

    mcv::Mat Fpre = vt.row(8).reshape(0, 3);

    mcv::SVDecomp(Fpre, w, u, vt, mcv::SVD::MODIFY_A | mcv::SVD::FULL_UV);

    w.at<float>(2) = 0.0f;

    return u * mcv::Mat::diag(w) * vt;
}

float Initializer::CheckHomography(const mcv::Mat &H21, const mcv::Mat &H12, vector<bool> &vbMatchesInliers, float sigma, int &nInliers)
{
    const int N = mvMatches12.size();
    nInliers = 0;

    const float h11 = H21.at<float>(0,0);
    const float h12 = H21.at<float>(0,1);
    const float h13 = H21.at<float>(0,2);
    const float h21 = H21.at<float>(1,0);
    const float h22 = H21.at<float>(1,1);
    const float h23 = H21.at<float>(1,2);
    const float h31 = H21.at<float>(2,0);
    const float h32 = H21.at<float>(2,1);
    const float h33 = H21.at<float>(2,2);

    const float h11inv = H12.at<float>(0,0);
    const float h12inv = H12.at<float>(0,1);
    const float h13inv = H12.at<float>(0,2);
    const float h21inv = H12.at<float>(1,0);
    const float h22inv = H12.at<float>(1,1);
    const float h23inv = H12.at<float>(1,2);
    const float h31inv = H12.at<float>(2,0);
    const float h32inv = H12.at<float>(2,1);
    const float h33inv = H12.at<float>(2,2);

    vbMatchesInliers.resize(N);

    float score = 0;

    const float th = OPTIMIZER_CHI2_TH_2D;
    const float thSigma2 = th * sigma * sigma;
    const float invSigmaSquare = 1.0f/(sigma*sigma);

    for(int i=0; i<N; i++)
    {
        bool bIn = true;

        const mcv::KeyPoint &kp1 = mvKeys1[mvMatches12[i].first];
        const mcv::KeyPoint &kp2 = mvKeys2[mvMatches12[i].second];

        const float u1 = kp1.pt.x;
        const float v1 = kp1.pt.y;
        const float u2 = kp2.pt.x;
        const float v2 = kp2.pt.y;

        // x2in1 = H12*x2
        const float w2in1 = h31inv*u2 + h32inv*v2 + h33inv;
        // 单应矩阵整体符号不影响平方误差，只排除 w = 0 的无穷远点。
        // 正深度由 CheckRT 检查。
        if (w2in1 == 0.0f)
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        const float u2in1_w = h11inv*u2 + h12inv*v2 + h13inv;
        const float v2in1_w = h21inv*u2 + h22inv*v2 + h23inv;
        const float du1 = u1*w2in1 - u2in1_w;
        const float dv1 = v1*w2in1 - v2in1_w;
        const float squareDist1_w2 = du1*du1 + dv1*dv1;

        if (squareDist1_w2 > thSigma2 * (w2in1 * w2in1))
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        // x1in2 = H21*x1
        const float w1in2 = h31*u1 + h32*v1 + h33;
        if (w1in2 == 0.0f)
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        const float u1in2_w = h11*u1 + h12*v1 + h13;
        const float v1in2_w = h21*u1 + h22*v1 + h23;
        const float du2 = u2*w1in2 - u1in2_w;
        const float dv2 = v2*w1in2 - v1in2_w;
        const float squareDist2_w2 = du2*du2 + dv2*dv2;

        if (squareDist2_w2 > thSigma2 * (w1in2 * w1in2))
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        // 仅对完全通过的内点计算精确 score
        const float inv_w2in1 = 1.0f / w2in1;
        const float inv_w1in2 = 1.0f / w1in2;
        const float squareDist1 = squareDist1_w2 * (inv_w2in1 * inv_w2in1);
        const float squareDist2 = squareDist2_w2 * (inv_w1in2 * inv_w1in2);
        score += th * 2.0f - (squareDist1 + squareDist2) * invSigmaSquare;
        vbMatchesInliers[i] = true;
        nInliers++;
    }

    return score;
}

float Initializer::CheckFundamental(const mcv::Mat &F21, vector<bool> &vbMatchesInliers, float sigma, int &nInliers)
{
    const int N = mvMatches12.size();
    nInliers = 0;

    const float f11 = F21.at<float>(0,0);
    const float f12 = F21.at<float>(0,1);
    const float f13 = F21.at<float>(0,2);
    const float f21 = F21.at<float>(1,0);
    const float f22 = F21.at<float>(1,1);
    const float f23 = F21.at<float>(1,2);
    const float f31 = F21.at<float>(2,0);
    const float f32 = F21.at<float>(2,1);
    const float f33 = F21.at<float>(2,2);

    vbMatchesInliers.resize(N);

    float score = 0;

    const float th = OPTIMIZER_CHI2_TH_1D;
    const float thScore = OPTIMIZER_CHI2_TH_2D;

    const float thSigma2 = th * sigma * sigma;
    const float invSigmaSquare = 1.0f/(sigma*sigma);

    for(int i=0; i<N; i++)
    {
        const mcv::KeyPoint &kp1 = mvKeys1[mvMatches12[i].first];
        const mcv::KeyPoint &kp2 = mvKeys2[mvMatches12[i].second];

        const float u1 = kp1.pt.x;
        const float v1 = kp1.pt.y;
        const float u2 = kp2.pt.x;
        const float v2 = kp2.pt.y;

        // l2 = F21 * x1 = (a2, b2, c2)
        const float a2 = f11*u1 + f12*v1 + f13;
        const float b2 = f21*u1 + f22*v1 + f23;
        const float c2 = f31*u1 + f32*v1 + f33;

        const float num2 = a2*u2 + b2*v2 + c2;
        const float den2 = a2*a2 + b2*b2;
        if (den2 < 1e-12f)
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        const float num2_sq = num2 * num2;
        if (num2_sq > thSigma2 * den2)
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        // l1 = x2t * F21 = (a1, b1, c1)
        const float a1 = f11*u2 + f21*v2 + f31;
        const float b1 = f12*u2 + f22*v2 + f32;
        const float c1 = f13*u2 + f23*v2 + f33;

        const float num1 = a1*u1 + b1*v1 + c1;
        const float den1 = a1*a1 + b1*b1;
        if (den1 < 1e-12f)
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        const float num1_sq = num1 * num1;
        if (num1_sq > thSigma2 * den1)
        {
            vbMatchesInliers[i] = false;
            continue;
        }

        // 仅在确认是内点时计算 score
        const float squareDist1 = num2_sq / den2;
        const float squareDist2 = num1_sq / den1;
        score += thScore * 2.0f - (squareDist1 + squareDist2) * invSigmaSquare;
        vbMatchesInliers[i] = true;
        nInliers++;
    }

    return score;
}

bool Initializer::ReconstructF(vector<bool> &vbMatchesInliers, mcv::Mat &F21, mcv::Mat &K,
                            mcv::Mat &R21, mcv::Mat &t21, vector<mcv::Point3f> &vP3D, vector<bool> &vbTriangulated, float minParallax, int minTriangulated)
{
    int N=0;
    for(size_t i=0, iend = vbMatchesInliers.size() ; i<iend; i++)
        if(vbMatchesInliers[i])
            N++;

    const float minGoodRatio = (N < INITIALIZER_GOOD_RATIO_SMALL_N) ? INITIALIZER_GOOD_RATIO_SMALL : INITIALIZER_GOOD_RATIO_LARGE;
    const int minTri = std::min(minTriangulated, std::max(INITIALIZER_MIN_TRI_HARD, N/2));

    // 从基础矩阵计算本质矩阵
    mcv::Mat E21 = K.t()*F21*K;

    mcv::Mat R1, R2, t;

    // 恢复4种运动假设
    DecomposeE(E21,R1,R2,t);

    mcv::Mat t1=t;
    mcv::Mat t2=-t;

    // 使用4种假设重构并检查
    vector<mcv::Point3f> vP3D1, vP3D2, vP3D3, vP3D4;
    vector<bool> vbTriangulated1,vbTriangulated2,vbTriangulated3, vbTriangulated4;
    float parallax1,parallax2, parallax3, parallax4;

    int nGood1 = CheckRT(R1,t1,mvKeys1,mvKeys2,mvMatches12,vbMatchesInliers,K, vP3D1, INITIALIZER_REPROJ_TH_FACTOR*mSigma2, vbTriangulated1, parallax1);
    int nGood2 = CheckRT(R2,t1,mvKeys1,mvKeys2,mvMatches12,vbMatchesInliers,K, vP3D2, INITIALIZER_REPROJ_TH_FACTOR*mSigma2, vbTriangulated2, parallax2);
    int nGood3 = CheckRT(R1,t2,mvKeys1,mvKeys2,mvMatches12,vbMatchesInliers,K, vP3D3, INITIALIZER_REPROJ_TH_FACTOR*mSigma2, vbTriangulated3, parallax3);
    int nGood4 = CheckRT(R2,t2,mvKeys1,mvKeys2,mvMatches12,vbMatchesInliers,K, vP3D4, INITIALIZER_REPROJ_TH_FACTOR*mSigma2, vbTriangulated4, parallax4);

    int maxGood = max(nGood1,max(nGood2,max(nGood3,nGood4)));

    R21 = mcv::Mat();
    t21 = mcv::Mat();

    int nMinGood = max(static_cast<int>(minGoodRatio*N),minTri);

    int nsimilar = 0;
    if(nGood1>INITIALIZER_NGOOD_SIMILAR_RATIO*maxGood)
        nsimilar++;
    if(nGood2>INITIALIZER_NGOOD_SIMILAR_RATIO*maxGood)
        nsimilar++;
    if(nGood3>INITIALIZER_NGOOD_SIMILAR_RATIO*maxGood)
        nsimilar++;
    if(nGood4>INITIALIZER_NGOOD_SIMILAR_RATIO*maxGood)
        nsimilar++;

    // 无明确优胜者或三角测量点不足时拒绝初始化
    if(maxGood<nMinGood || nsimilar>1)
    {
        return false;
    }

    // 若最佳重建的视差足够则用它初始化
    if(maxGood==nGood1)
    {
        if(parallax1>minParallax)
        {
            vP3D = vP3D1;
            vbTriangulated = vbTriangulated1;

            R1.copyTo(R21);
            t1.copyTo(t21);
            return true;
        }
    }else if(maxGood==nGood2)
    {
        if(parallax2>minParallax)
        {
            vP3D = vP3D2;
            vbTriangulated = vbTriangulated2;

            R2.copyTo(R21);
            t1.copyTo(t21);
            return true;
        }
    }else if(maxGood==nGood3)
    {
        if(parallax3>minParallax)
        {
            vP3D = vP3D3;
            vbTriangulated = vbTriangulated3;

            R1.copyTo(R21);
            t2.copyTo(t21);
            return true;
        }
    }else if(maxGood==nGood4)
    {
        if(parallax4>minParallax)
        {
            vP3D = vP3D4;
            vbTriangulated = vbTriangulated4;

            R2.copyTo(R21);
            t2.copyTo(t21);
            return true;
        }
    }

    return false;
}

bool Initializer::ReconstructH(vector<bool> &vbMatchesInliers, mcv::Mat &H21, mcv::Mat &K,
                      mcv::Mat &R21, mcv::Mat &t21, vector<mcv::Point3f> &vP3D, vector<bool> &vbTriangulated, float minParallax, int minTriangulated)
{
    int N=0;
    for(size_t i=0, iend = vbMatchesInliers.size() ; i<iend; i++)
        if(vbMatchesInliers[i])
            N++;

    const float minGoodRatio = (N < INITIALIZER_GOOD_RATIO_SMALL_N) ? INITIALIZER_GOOD_RATIO_SMALL : INITIALIZER_GOOD_RATIO_LARGE;
    const int minTri = std::min(minTriangulated, std::max(INITIALIZER_MIN_TRI_HARD, N/2));

    // 使用Faugeras (1988) 平面场景方法恢复8种运动假设

    mcv::Mat invK = K.inv();
    mcv::Mat A = invK*H21*K;

    mcv::Mat U,w,Vt,V;
    mcv::SVD::compute(A,w,U,Vt,mcv::SVD::FULL_UV);
    V=Vt.t();

    float s = mcv::determinant(U)*mcv::determinant(Vt);

    float d1 = w.at<float>(0);
    float d2 = w.at<float>(1);
    float d3 = w.at<float>(2);

    if (!(d3 > 0.f) || !std::isfinite(d1) || !(d1/d2 >= INITIALIZER_SINGULAR_RATIO)
        || !(d2/d3 >= INITIALIZER_SINGULAR_RATIO))
    {
        return false;
    }

    // 预计算平方值和公共子表达式
    const float d1sq = d1*d1;
    const float d2sq = d2*d2;
    const float d3sq = d3*d3;
    const float d1sq_m_d3sq = d1sq - d3sq; // d1²-d3² 在多处使用
    if (!(d1sq_m_d3sq > 0.f) || !std::isfinite(d1sq)) return false;

    vector<mcv::Mat> vR, vt, vn;
    vR.reserve(8);
    vt.reserve(8);
    vn.reserve(8);

    // n'=[x1 0 x3] 4种可能性 e1=e3=1, e1=1 e3=-1, e1=-1 e3=1, e1=e3=-1
    float aux1 = sqrt((d1sq-d2sq)/d1sq_m_d3sq);
    float aux3 = sqrt((d2sq-d3sq)/d1sq_m_d3sq);
    float x1[] = {aux1,aux1,-aux1,-aux1};
    float x3[] = {aux3,-aux3,aux3,-aux3};

    // 情况 d'=d2
    float aux_stheta = sqrt((d1sq-d2sq)*(d2sq-d3sq))/((d1+d3)*d2);

    float ctheta = (d2sq+d1*d3)/((d1+d3)*d2);
    float stheta[] = {aux_stheta, -aux_stheta, -aux_stheta, aux_stheta};

    for(int i=0; i<4; i++)
    {
        mcv::Mat Rp=mcv::Mat::eye(3,3,MCV_32F);
        Rp.at<float>(0,0)=ctheta;
        Rp.at<float>(0,2)=-stheta[i];
        Rp.at<float>(2,0)=stheta[i];
        Rp.at<float>(2,2)=ctheta;

        mcv::Mat R = s*U*Rp*Vt;
        vR.push_back(R);

        mcv::Mat tp(3,1,MCV_32F);
        tp.at<float>(0)=x1[i];
        tp.at<float>(1)=0;
        tp.at<float>(2)=-x3[i];
        tp*=d1-d3;

        mcv::Mat t = U*tp;
        const double length = mcv::norm(t);
        if (!(length > 0.) || !std::isfinite(length)) return false;
        vt.push_back(t/length);

        mcv::Mat np(3,1,MCV_32F);
        np.at<float>(0)=x1[i];
        np.at<float>(1)=0;
        np.at<float>(2)=x3[i];

        mcv::Mat n = V*np;
        if(n.at<float>(2)<0)
            n=-n;
        vn.push_back(n);
    }

    // 情况 d'=-d2
    float aux_sphi = sqrt((d1sq-d2sq)*(d2sq-d3sq))/((d1-d3)*d2);

    float cphi = (d1*d3-d2sq)/((d1-d3)*d2);
    float sphi[] = {aux_sphi, -aux_sphi, -aux_sphi, aux_sphi};

    for(int i=0; i<4; i++)
    {
        mcv::Mat Rp=mcv::Mat::eye(3,3,MCV_32F);
        Rp.at<float>(0,0)=cphi;
        Rp.at<float>(0,2)=sphi[i];
        Rp.at<float>(1,1)=-1;
        Rp.at<float>(2,0)=sphi[i];
        Rp.at<float>(2,2)=-cphi;

        mcv::Mat R = s*U*Rp*Vt;
        vR.push_back(R);

        mcv::Mat tp(3,1,MCV_32F);
        tp.at<float>(0)=x1[i];
        tp.at<float>(1)=0;
        tp.at<float>(2)=x3[i];
        tp*=d1+d3;

        mcv::Mat t = U*tp;
        const double length = mcv::norm(t);
        if (!(length > 0.) || !std::isfinite(length)) return false;
        vt.push_back(t/length);

        mcv::Mat np(3,1,MCV_32F);
        np.at<float>(0)=x1[i];
        np.at<float>(1)=0;
        np.at<float>(2)=x3[i];

        mcv::Mat n = V*np;
        if(n.at<float>(2)<0)
            n=-n;
        vn.push_back(n);
    }

    int bestGood = 0;
    int secondBestGood = 0;
    int bestSolutionIdx = -1;
    float bestParallax = -1;
    vector<mcv::Point3f> bestP3D;
    vector<bool> bestTriangulated;

    // 通过三角化点与视差校验全部假设，不采用 Faugeras 论文的可见性约束
    for(size_t i=0; i<8; i++)
    {
        float parallaxi;
        vector<mcv::Point3f> vP3Di;
        vector<bool> vbTriangulatedi;
        int nGood = CheckRT(vR[i],vt[i],mvKeys1,mvKeys2,mvMatches12,vbMatchesInliers,K,vP3Di, INITIALIZER_REPROJ_TH_FACTOR*mSigma2, vbTriangulatedi, parallaxi);

        if(nGood>bestGood)
        {
            secondBestGood = bestGood;
            bestGood = nGood;
            bestSolutionIdx = i;
            bestParallax = parallaxi;
            bestP3D = vP3Di;
            bestTriangulated = vbTriangulatedi;
        }
        else if(nGood>secondBestGood)
        {
            secondBestGood = nGood;
        }
    }

    if(secondBestGood<INITIALIZER_BEST_RATIO*bestGood && bestParallax>=minParallax && bestGood>minTri && bestGood>minGoodRatio*N)
    {
        vR[bestSolutionIdx].copyTo(R21);
        vt[bestSolutionIdx].copyTo(t21);
        vP3D = bestP3D;
        vbTriangulated = bestTriangulated;

        return true;
    }

    return false;
}

void Initializer::Triangulate(const mcv::KeyPoint &kp1, const mcv::KeyPoint &kp2, const mcv::Mat &P1, const mcv::Mat &P2, mcv::Mat &x3D)
{
    // 线性三角化（公共 DLT 实现，见 Converter::TriangulateDLT）
    if (!Converter::TriangulateDLT(P1, P2, kp1.pt.x, kp1.pt.y, kp2.pt.x, kp2.pt.y, x3D))
    {
        // w==0 退化时填充 inf，由 CheckRT 的 isfinite 检查兜底拒绝该点。
        const float inf = std::numeric_limits<float>::infinity();
        x3D = (mcv::Mat_<float>(3,1) << inf, inf, inf);
    }
}

bool Initializer::Normalize(const vector<mcv::KeyPoint> &vKeys, vector<mcv::Point2f> &vNormalizedPoints, mcv::Mat &T)
{
    float meanX = 0;
    float meanY = 0;
    const int N = vKeys.size();

    vNormalizedPoints.resize(N);

    for(int i=0; i<N; i++)
    {
        meanX += vKeys[i].pt.x;
        meanY += vKeys[i].pt.y;
    }

    const float invN = 1.0f / N;
    meanX *= invN;
    meanY *= invN;

    float meanDevX = 0;
    float meanDevY = 0;

    for(int i=0; i<N; i++)
    {
        float dx = vKeys[i].pt.x - meanX;
        float dy = vKeys[i].pt.y - meanY;

        vNormalizedPoints[i].x = dx;
        vNormalizedPoints[i].y = dy;

        meanDevX += (dx > 0) ? dx : -dx;
        meanDevY += (dy > 0) ? dy : -dy;
    }

    meanDevX *= invN;
    meanDevY *= invN;

    if (!(meanDevX > 0 && meanDevY > 0) || !std::isfinite(meanDevX + meanDevY)) return false;
    float sX = 1.0f/meanDevX;
    float sY = 1.0f/meanDevY;

    for(int i=0; i<N; i++)
    {
        vNormalizedPoints[i].x *= sX;
        vNormalizedPoints[i].y *= sY;
    }

    T = mcv::Mat::eye(3,3,MCV_32F);
    T.at<float>(0,0) = sX;
    T.at<float>(1,1) = sY;
    T.at<float>(0,2) = -meanX*sX;
    T.at<float>(1,2) = -meanY*sY;
    return std::isfinite(sX) && std::isfinite(sY);
}

int Initializer::CheckRT(const mcv::Mat &R, const mcv::Mat &t, const vector<mcv::KeyPoint> &vKeys1, const vector<mcv::KeyPoint> &vKeys2,
                       const vector<Match> &vMatches12, vector<bool> &vbMatchesInliers,
                       const mcv::Mat &K, vector<mcv::Point3f> &vP3D, float th2, vector<bool> &vbGood, float &parallax)
{
    // 校准参数
    const float fx = K.at<float>(0,0);
    const float fy = K.at<float>(1,1);
    const float cx = K.at<float>(0,2);
    const float cy = K.at<float>(1,2);

    vbGood = vector<bool>(vKeys1.size(),false);
    vP3D.resize(vKeys1.size());

    vector<float> vCosParallax;
    vCosParallax.reserve(vKeys1.size());

    // 相机1投影矩阵K[I|0]
    mcv::Mat P1(3,4,MCV_32F,mcv::Scalar(0));
    K.copyTo(P1.rowRange(0,3).colRange(0,3));

    // 相机2投影矩阵K[R|t]
    mcv::Mat P2(3,4,MCV_32F);
    R.copyTo(P2.rowRange(0,3).colRange(0,3));
    t.copyTo(P2.rowRange(0,3).col(3));
    P2 = K*P2;

    mcv::Mat O2 = -R.t()*t;
    const float Q1[3] = {0.0f, 0.0f, 0.0f};
    const float Q2[3] = {O2.at<float>(0), O2.at<float>(1), O2.at<float>(2)};
    const double O2x = Q2[0], O2y = Q2[1], O2z = Q2[2];

    // R、t 取成 double 标量
    const double r00 = R.at<float>(0,0), r01 = R.at<float>(0,1), r02 = R.at<float>(0,2), t0 = t.at<float>(0);
    const double r10 = R.at<float>(1,0), r11 = R.at<float>(1,1), r12 = R.at<float>(1,2), t1 = t.at<float>(1);
    const double r20 = R.at<float>(2,0), r21 = R.at<float>(2,1), r22 = R.at<float>(2,2), t2 = t.at<float>(2);

    int nGood=0;

    for(size_t i=0, iend=vMatches12.size();i<iend;i++)
    {
        if(!vbMatchesInliers[i])
            continue;

        const mcv::KeyPoint &kp1 = vKeys1[vMatches12[i].first];
        const mcv::KeyPoint &kp2 = vKeys2[vMatches12[i].second];
        float p3dC1[3];

        // 闭式三角化（double 法方程）：复用外层预计算的相机光心
        if (!Converter::TriangulateWithCenters(P1, P2, Q1, Q2, kp1.pt.x, kp1.pt.y, kp2.pt.x, kp2.pt.y, p3dC1))
        {
            vbGood[vMatches12[i].first]=false;
            continue;
        }

        if(!isfinite(p3dC1[0]) || !isfinite(p3dC1[1]) || !isfinite(p3dC1[2]))
        {
            vbGood[vMatches12[i].first]=false;
            continue;
        }

        const double X = p3dC1[0], Y = p3dC1[1], Z = p3dC1[2];

        // 检查视差：相机 1 光心在原点，normal1 = X；normal2 = X - O2
        const double n2x = X - O2x, n2y = Y - O2y, n2z = Z - O2z;
        const double dist1Sq = X*X + Y*Y + Z*Z;
        const double dist2Sq = n2x*n2x + n2y*n2y + n2z*n2z;
        const double dotProd = X*n2x + Y*n2y + Z*n2z;

        const double product = dist1Sq * dist2Sq;
        if (!(product > 0.) || !std::isfinite(product) || Z == 0.) continue;
        const float cosParallax = std::max(-1.f, std::min(1.f, float(dotProd/std::sqrt(product))));

        // 检查第一个相机前方的深度（仅当有足够的视差时，因为"无限远"点容易变为负深度）
        if(Z<=0 && cosParallax<INITIALIZER_PARALLAX_COS_TH)
            continue;

        // 检查第二个相机前方的深度
        const double X2 = r00*X + r01*Y + r02*Z + t0;
        const double Y2 = r10*X + r11*Y + r12*Z + t1;
        const double Z2 = r20*X + r21*Y + r22*Z + t2;

        if (Z2 == 0 || (Z2<=0 && cosParallax<INITIALIZER_PARALLAX_COS_TH))
            continue;

        // 检查第一幅图像中的重投影误差
        const double invZ1 = 1.0/Z;
        const double im1x = fx*X*invZ1+cx;
        const double im1y = fy*Y*invZ1+cy;

        const double squareError1 = (im1x-kp1.pt.x)*(im1x-kp1.pt.x)+(im1y-kp1.pt.y)*(im1y-kp1.pt.y);

        if (!(squareError1 <= th2))
            continue;

        // 检查第二幅图像中的重投影误差
        const double invZ2 = 1.0/Z2;
        const double im2x = fx*X2*invZ2+cx;
        const double im2y = fy*Y2*invZ2+cy;

        const double squareError2 = (im2x-kp2.pt.x)*(im2x-kp2.pt.x)+(im2y-kp2.pt.y)*(im2y-kp2.pt.y);

        if (!(squareError2 <= th2))
            continue;

        vCosParallax.push_back(cosParallax);
        vP3D[vMatches12[i].first] = mcv::Point3f(p3dC1[0],p3dC1[1],p3dC1[2]);
        nGood++;

        if(cosParallax<INITIALIZER_PARALLAX_COS_TH)
            vbGood[vMatches12[i].first]=true;
    }

    if(nGood>0)
    {
        sort(vCosParallax.begin(),vCosParallax.end());

        size_t idx = min(INITIALIZER_PARALLAX_PERCENTILE,int(vCosParallax.size()-1));
        parallax = acos(vCosParallax[idx])*180/MCV_PI;
    }
    else
        parallax=0;

    return nGood;
}

void Initializer::DecomposeE(const mcv::Mat &E, mcv::Mat &R1, mcv::Mat &R2, mcv::Mat &t)
{
    mcv::Mat u,w,vt;
    mcv::SVD::compute(E,w,u,vt);

    u.col(2).copyTo(t);
    t=t/mcv::norm(t);

    mcv::Mat W(3,3,MCV_32F,mcv::Scalar(0));
    W.at<float>(0,1)=-1;
    W.at<float>(1,0)=1;
    W.at<float>(2,2)=1;

    R1 = u*W*vt;
    if(mcv::determinant(R1)<0)
        R1=-R1;

    R2 = u*W.t()*vt;
    if(mcv::determinant(R2)<0)
        R2=-R2;
}

} // namespace ORB_SLAM2