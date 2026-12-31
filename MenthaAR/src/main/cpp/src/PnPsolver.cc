/**
* This file is part of ORB-SLAM2.
* This file is a modified version of EPnP <http://cvlab.epfl.ch/EPnP/index.php>, see FreeBSD license below.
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

/**
* Copyright (c) 2009, V. Lepetit, EPFL
* All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:
*
* 1. Redistributions of source code must retain the above copyright notice, this
*    list of conditions and the following disclaimer.
* 2. Redistributions in binary form must reproduce the above copyright notice,
*    this list of conditions and the following disclaimer in the documentation
*    and/or other materials provided with the distribution.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
* ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
* WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
* ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
* (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
* LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
* ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
* (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
* SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*
* The views and conclusions contained in the software and documentation are those
* of the authors and should not be interpreted as representing official policies,
*   either expressed or implied, of the FreeBSD Project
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

#include "Common.h"
#include "PnPsolver.h"
#include "../Thirdparty/Eigen/Eigenvalues"
#include "mcv/linalg.h"
#include "mcv/decomp.h"
#include "mcv/types.h"
#include "mcv/mcv.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

namespace ORB_SLAM2
{

namespace
{

inline double dmGet(const DMat* M, int i, int j) { return M->db[i * M->cols + j]; }
inline void dmSet(DMat* M, int i, int j, double v) { M->db[i * M->cols + j] = v; }

// n x n 方阵的 SVD：w 为奇异值，ut 输出 U 的转置（每行一个左奇异向量），vt（可空）输出 Vt
void SvdSquare(const double* a, int n, double* w, double* ut, double* vt)
{
    std::vector<double> mw, mu, mvt;
    mcv::linalg::Svd<double>(a, n, n, 0, mw, mu, mvt);
    for(int i = 0; i < n; i++) {
        w[i] = mw[i];
        for(int j = 0; j < n; j++) {
            ut[n * i + j] = mu[n * j + i];
            if(vt)
                vt[n * i + j] = mvt[n * i + j];
        }
    }
}

}

PnPsolver::PnPsolver(const Frame &F, const vector<MapPoint*> &vpMapPointMatches):
    pws(0), us(0), alphas(0), pcs(0), maximum_number_of_correspondences(0), number_of_correspondences(0), mnInliersi(0),
    mnIterations(0), mnBestInliers(0), N(0), mLcg(0)
{
    mvpMapPointMatches = vpMapPointMatches;
    mvP2D.reserve(F.mvpMapPoints.size());
    mvSigma2.reserve(F.mvpMapPoints.size());
    mvP3Dw.reserve(F.mvpMapPoints.size());
    mvKeyPointIndices.reserve(F.mvpMapPoints.size());
    for(size_t i=0, iend=vpMapPointMatches.size(); i<iend; i++)
    {
        MapPoint* pMP = vpMapPointMatches[i];

        if(pMP)
        {
            if(!pMP->isBad())
            {
                const mcv::KeyPoint &kp = F.mvKeysUn[i];

                mvP2D.push_back(kp.pt);
                mvSigma2.push_back(F.mvLevelSigma2[kp.octave]);

                mcv::Point3f Pw;
                pMP->GetWorldPos(Pw);
                mvP3Dw.push_back(Pw);

                mvKeyPointIndices.push_back(i);
            }
        }
    }

    // 设置相机校准参数
    fu = F.fx;
    fv = F.fy;
    uc = F.cx;
    vc = F.cy;

    SetRansacParameters();
}

PnPsolver::PnPsolver(double _fu, double _fv, double _uc, double _vc):
    pws(0), us(0), alphas(0), pcs(0), maximum_number_of_correspondences(0), number_of_correspondences(0), mnInliersi(0),
    mnIterations(0), mnBestInliers(0), N(0), mLcg(0)
{
    fu = _fu;
    fv = _fv;
    uc = _uc;
    vc = _vc;
    SetRansacParameters();
}

PnPsolver::~PnPsolver()
{
  delete [] pws;
  delete [] us;
  delete [] alphas;
  delete [] pcs;
}

void PnPsolver::SetRansacParameters(double probability, int minInliers, int maxIterations, int minSet, float epsilon, float th2)
{
    mRansacProb = probability;
    mRansacMinInliers = minInliers;
    mRansacMaxIts = max(1, maxIterations);
    mRansacEpsilon = std::isfinite(epsilon) ? max(0.0f, min(epsilon, 1.0f)) : PNP_RANSAC_EPSILON;
    mRansacMinSet = max(4, minSet);

    N = mvP2D.size();

    mvbInliersi.resize(N);

    // 根据对应点的数量调整参数
    int nMinInliers = N*mRansacEpsilon;
    if(nMinInliers<mRansacMinInliers)
        nMinInliers=mRansacMinInliers;
    if(nMinInliers<mRansacMinSet)
        nMinInliers=mRansacMinSet;
    mRansacMinInliers = nMinInliers;
    mvRansacSample.resize(N >= mRansacMinInliers ? mRansacMinSet : 0);

    // 对应点不足时 iterate 会直接返回，无需计算内点比例。
    if(N <= mRansacMinInliers || mRansacEpsilon >= 1.0f) {
        mRansacMaxIts = 1;
    } else {
        mRansacEpsilon = max(mRansacEpsilon, static_cast<float>(mRansacMinInliers) / N);
        mRansacMaxIts = RansacBudget(N,mRansacMinInliers,mRansacMinSet,mRansacProb,mRansacMaxIts);
    }
    mnAdaptiveMaxIts = mRansacMaxIts;

    mvMaxError.resize(mvSigma2.size());
    for(size_t i=0; i<mvSigma2.size(); i++)
        mvMaxError[i] = mvSigma2[i]*th2;
}

mcv::Mat PnPsolver::find(vector<bool> &vbInliers, int &nInliers)
{
    bool bFlag;
    return iterate(mRansacMaxIts,bFlag,vbInliers,nInliers);
}

mcv::Mat PnPsolver::iterate(int nIterations, bool &bNoMore, vector<bool> &vbInliers, int &nInliers)
{
    try {
        bNoMore = false;
        vbInliers.clear();
        nInliers=0;

        if(N<mRansacMinInliers)
        {
            bNoMore = true;
            return mcv::Mat();
        }

        // 采样去重使用 used 位图
        set_maximum_number_of_correspondences(mRansacMinSet);
        vector<bool> vUsed(N, false);

        int nCurrentIterations = 0;
        // 自适应 RANSAC 提前终止：上限保存在成员 mnAdaptiveMaxIts 中并跨调用生效
        while(mnIterations<mnAdaptiveMaxIts && nCurrentIterations<nIterations)
        {
            nCurrentIterations++;
            mnIterations++;
            reset_correspondences();

            // 获取最小点集
            for(int i = 0; i < mRansacMinSet; ++i)
            {
                int idx;
                do {
                    idx = mLcg.randomInt(0, N-1);
                } while(vUsed[idx]);
                vUsed[idx] = true;
                mvRansacSample[i] = idx;

                add_correspondence(mvP3Dw[idx].x,mvP3Dw[idx].y,mvP3Dw[idx].z,mvP2D[idx].x,mvP2D[idx].y);
            }
            for(int idx : mvRansacSample)
                vUsed[idx] = false;

            // 计算相机位姿
            if (!std::isfinite(compute_pose(mRi, mti))) continue;

            // 检查内点
            CheckInliers();

            if(mnInliersi>=mRansacMinInliers)
            {
                // 记录当前最优解
                if(mnInliersi>mnBestInliers)
                {
                    mvbBestInliers.swap(mvbInliersi); // CheckInliers 每轮整份重写 mvbInliersi，交换即可
                    if((int)mvbInliersi.size()!=N) mvbInliersi.resize(N);
                    mnBestInliers = mnInliersi;

                    mcv::Mat Rcw(3,3,MCV_64F,mRi);
                    mcv::Mat tcw(3,1,MCV_64F,mti);
                    Rcw.convertTo(Rcw,MCV_32F);
                    tcw.convertTo(tcw,MCV_32F);
                    mBestTcw = mcv::Mat::eye(4,4,MCV_32F);
                    Rcw.copyTo(mBestTcw.rowRange(0,3).colRange(0,3));
                    tcw.copyTo(mBestTcw.rowRange(0,3).col(3));

                    // 仅在新最佳解时 Refine
                    if(Refine())
                    {
                        nInliers = mnRefinedInliers;
                        vbInliers = vector<bool>(mvpMapPointMatches.size(),false);
                        for(int i=0; i<N; i++)
                        {
                            if(mvbRefinedInliers[i])
                                vbInliers[mvKeyPointIndices[i]] = true;
                        }
                        return mRefinedTcw.clone();
                    }
                }

            }

            // 基于当前内点率自适应更新RANSAC最大迭代次数：N = log(1-p)/log(1-(1-e)^s)
            // 置信度p=0.99，最小样本集s=4，e为当前外点率
            if (mnBestInliers > mRansacMinSet && mnIterations > PNP_ADAPTIVE_START_ITER) {
                const double bestInlierRatio = (double)mnBestInliers / (double)N;
                if (bestInlierRatio > PNP_ADAPTIVE_MIN_RATIO) {
                mnAdaptiveMaxIts = RansacBudget(N,mnBestInliers,mRansacMinSet,mRansacProb,
                                               mnAdaptiveMaxIts,PNP_ADAPTIVE_SAFETY_FACTOR);
                }
            }
        }

        if(mnIterations>=mnAdaptiveMaxIts)
        {
            bNoMore=true;
            if(mnBestInliers>=mRansacMinInliers)
            {
                nInliers=mnBestInliers;
                vbInliers = vector<bool>(mvpMapPointMatches.size(),false);
                for(int i=0; i<N; i++)
                {
                    if(mvbBestInliers[i])
                        vbInliers[mvKeyPointIndices[i]] = true;
                }
                return mBestTcw.clone();
            }
        }

        return mcv::Mat();
    } catch(const mcv::Exception& e) {
        LOGE("PnP求解器::OpenCV异常: %s", e.what());
        return mcv::Mat();
    } catch(const std::exception& e) {
        LOGE("PnP求解器::标准异常: %s", e.what());
        return mcv::Mat();
    } catch(...) {
        LOGE("PnP求解器::未知异常");
        return mcv::Mat();
    }
}

bool PnPsolver::Refine()
{
    vector<int> vIndices;
    vIndices.reserve(mvbBestInliers.size());

    for(size_t i=0; i<mvbBestInliers.size(); i++)
    {
        if(mvbBestInliers[i])
        {
            vIndices.push_back(i);
        }
    }

    set_maximum_number_of_correspondences(vIndices.size());

    reset_correspondences();

    for(size_t i=0; i<vIndices.size(); i++)
    {
        int idx = vIndices[i];
        add_correspondence(mvP3Dw[idx].x,mvP3Dw[idx].y,mvP3Dw[idx].z,mvP2D[idx].x,mvP2D[idx].y);
    }

    // 计算相机位姿
    if (!std::isfinite(compute_pose(mRi, mti))) return false;

    // 检查内点
    CheckInliers();

    mnRefinedInliers =mnInliersi;
    mvbRefinedInliers = mvbInliersi;

    if(mnInliersi>mRansacMinInliers)
    {
        mcv::Mat Rcw(3,3,MCV_64F,mRi);
        mcv::Mat tcw(3,1,MCV_64F,mti);
        Rcw.convertTo(Rcw,MCV_32F);
        tcw.convertTo(tcw,MCV_32F);
        mRefinedTcw = mcv::Mat::eye(4,4,MCV_32F);
        Rcw.copyTo(mRefinedTcw.rowRange(0,3).colRange(0,3));
        tcw.copyTo(mRefinedTcw.rowRange(0,3).col(3));
        return true;
    }

    return false;
}

void PnPsolver::CheckInliers()
{
    mnInliersi=0;

    // 判据在 double 中计算，Zc<=0 直接判为外点
    // ((u-uc)*Zc-fu*Xc)^2 + ((v-vc)*Zc-fv*Yc)^2 < e^2*Zc^2
    for(int i=0; i<N; i++)
    {
        const mcv::Point3f &P3Dw = mvP3Dw[i];
        const mcv::Point2f &P2D = mvP2D[i];

        const double Xc = mRi[0][0]*P3Dw.x+mRi[0][1]*P3Dw.y+mRi[0][2]*P3Dw.z+mti[0];
        const double Yc = mRi[1][0]*P3Dw.x+mRi[1][1]*P3Dw.y+mRi[1][2]*P3Dw.z+mti[1];
        const double Zc = mRi[2][0]*P3Dw.x+mRi[2][1]*P3Dw.y+mRi[2][2]*P3Dw.z+mti[2];

        // 相机后方的点与前方镜像点投影到同一像素，必须按深度符号排除
        if(Zc <= 0.0)
        {
            mvbInliersi[i]=false;
            continue;
        }

        const double distX = ((double)P2D.x - uc) * Zc - fu * Xc;
        const double distY = ((double)P2D.y - vc) * Zc - fv * Yc;
        const double error2Zc2 = distX*distX+distY*distY;

        if(error2Zc2 < (double)mvMaxError[i] * Zc * Zc)
        {
            mvbInliersi[i]=true;
            mnInliersi++;
        }
        else
        {
            mvbInliersi[i]=false;
        }
    }
}

void PnPsolver::set_maximum_number_of_correspondences(int n)
{
  if (maximum_number_of_correspondences < n) {
    delete [] pws;
    delete [] us;
    delete [] alphas;
    delete [] pcs;

    maximum_number_of_correspondences = n;
    pws = new double[3 * maximum_number_of_correspondences];
    us = new double[2 * maximum_number_of_correspondences];
    alphas = new double[4 * maximum_number_of_correspondences];
    pcs = new double[3 * maximum_number_of_correspondences];
  }
}

void PnPsolver::reset_correspondences(void)
{
  number_of_correspondences = 0;
}

void PnPsolver::add_correspondence(double X, double Y, double Z, double u, double v)
{
  pws[3 * number_of_correspondences    ] = X;
  pws[3 * number_of_correspondences + 1] = Y;
  pws[3 * number_of_correspondences + 2] = Z;

  us[2 * number_of_correspondences    ] = u;
  us[2 * number_of_correspondences + 1] = v;

  number_of_correspondences++;
}

void PnPsolver::choose_control_points(void)
{
  // 将C0作为参考点质心：
  cws[0][0] = cws[0][1] = cws[0][2] = 0;
  for(int i = 0; i < number_of_correspondences; i++)
    for(int j = 0; j < 3; j++)
      cws[0][j] += pws[3 * i + j];

  for(int j = 0; j < 3; j++)
    cws[0][j] /= number_of_correspondences;

  // 从参考点的PCA中获取C1、C2和C3：
  m_PW0_buffer.resize(number_of_correspondences * 3);
  DMat PW0 = {number_of_correspondences, 3, m_PW0_buffer.data()};

  double pw0tpw0[3 * 3], dc[3], uct[3 * 3];
  DMat PW0tPW0 = {3, 3, pw0tpw0};
  DMat DC = {3, 1, dc};
  DMat UCt = {3, 3, uct};

  for(int i = 0; i < number_of_correspondences; i++)
    for(int j = 0; j < 3; j++)
      PW0.db[3 * i + j] = pws[3 * i + j] - cws[0][j];

  mcv::linalg::MulTransposedAtA(PW0.db, number_of_correspondences, 3, pw0tpw0);
  SvdSquare(pw0tpw0, 3, dc, uct, 0);

  for(int i = 1; i < 4; i++) {
    double k = sqrt(dc[i - 1] / number_of_correspondences);
    for(int j = 0; j < 3; j++)
      cws[i][j] = cws[0][j] + k * uct[3 * (i - 1) + j];
  }
}

void PnPsolver::compute_barycentric_coordinates(void)
{
  double cc[3 * 3], cc_inv[3 * 3];

  for(int i = 0; i < 3; i++)
    for(int j = 1; j < 4; j++)
      cc[3 * i + j - 1] = cws[j][i] - cws[0][i];

  // 3x3 矩阵伴随闭式求逆
  const double m00 = cc[0], m01 = cc[1], m02 = cc[2];
  const double m10 = cc[3], m11 = cc[4], m12 = cc[5];
  const double m20 = cc[6], m21 = cc[7], m22 = cc[8];

  const double c00 = m11 * m22 - m12 * m21;
  const double c01 = m02 * m21 - m01 * m22;
  const double c02 = m01 * m12 - m02 * m11;
  const double c10 = m12 * m20 - m10 * m22;
  const double c11 = m00 * m22 - m02 * m20;
  const double c12 = m02 * m10 - m00 * m12;
  const double c20 = m10 * m21 - m11 * m20;
  const double c21 = m01 * m20 - m00 * m21;
  const double c22 = m00 * m11 - m01 * m10;

  const double det = m00 * c00 + m01 * c10 + m02 * c20;
  if(std::abs(det) > 1e-12) {
    const double invDet = 1.0 / det;
    cc_inv[0] = c00 * invDet; cc_inv[1] = c01 * invDet; cc_inv[2] = c02 * invDet;
    cc_inv[3] = c10 * invDet; cc_inv[4] = c11 * invDet; cc_inv[5] = c12 * invDet;
    cc_inv[6] = c20 * invDet; cc_inv[7] = c21 * invDet; cc_inv[8] = c22 * invDet;
  } else {
    // 退化奇异情况兜底
    DMat CC = {3, 3, cc};
    DMat CC_inv = {3, 3, cc_inv};
    mcv::linalg::InvertSVD<double>(cc, 3, 3, cc_inv);
  }

  double * ci = cc_inv;
  for(int i = 0; i < number_of_correspondences; i++) {
    double * pi = pws + 3 * i;
    double * a = alphas + 4 * i;

    for(int j = 0; j < 3; j++)
      a[1 + j] =
    ci[3 * j    ] * (pi[0] - cws[0][0]) +
    ci[3 * j + 1] * (pi[1] - cws[0][1]) +
    ci[3 * j + 2] * (pi[2] - cws[0][2]);
    a[0] = 1.0f - a[1] - a[2] - a[3];
  }
}

void PnPsolver::fill_M(DMat * M,
          const int row, const double * as, const double u, const double v)
{
  double * M1 = M->db + row * 12;
  double * M2 = M1 + 12;

  for(int i = 0; i < 4; i++) {
    M1[3 * i    ] = as[i] * fu;
    M1[3 * i + 1] = 0.0;
    M1[3 * i + 2] = as[i] * (uc - u);

    M2[3 * i    ] = 0.0;
    M2[3 * i + 1] = as[i] * fv;
    M2[3 * i + 2] = as[i] * (vc - v);
  }
}

void PnPsolver::compute_ccs(const double * betas, const double * ut)
{
  for(int i = 0; i < 4; i++)
    ccs[i][0] = ccs[i][1] = ccs[i][2] = 0.0f;

  for(int i = 0; i < 4; i++) {
    const double * v = ut + 12 * (11 - i);
    for(int j = 0; j < 4; j++)
      for(int k = 0; k < 3; k++)
    ccs[j][k] += betas[i] * v[3 * j + k];
  }
}

void PnPsolver::compute_pcs(void)
{
  for(int i = 0; i < number_of_correspondences; i++) {
    double * a = alphas + 4 * i;
    double * pc = pcs + 3 * i;

    for(int j = 0; j < 3; j++)
      pc[j] = a[0] * ccs[0][j] + a[1] * ccs[1][j] + a[2] * ccs[2][j] + a[3] * ccs[3][j];
  }
}

double PnPsolver::compute_pose(double R[3][3], double t[3])
{
  choose_control_points();
  compute_barycentric_coordinates();

  double mtm[12 * 12] = {0};

  for(int i = 0; i < number_of_correspondences; i++) {
    double u = us[2 * i];
    double v = us[2 * i + 1];
    const double* a = alphas + 4 * i;

    double m1_0[4], m1_2[4], m2_1[4], m2_2[4];
    for (int k = 0; k < 4; k++) {
      m1_0[k] = a[k] * fu;
      m1_2[k] = a[k] * (uc - u);
      m2_1[k] = a[k] * fv;
      m2_2[k] = a[k] * (vc - v);
    }

    for (int j = 0; j < 4; j++) {
      for (int k = j; k < 4; k++) {
        mtm[12 * (3 * j)     + (3 * k)]     += m1_0[j] * m1_0[k];
        mtm[12 * (3 * j)     + (3 * k + 2)] += m1_0[j] * m1_2[k];

        mtm[12 * (3 * j + 1) + (3 * k + 1)] += m2_1[j] * m2_1[k];
        mtm[12 * (3 * j + 1) + (3 * k + 2)] += m2_1[j] * m2_2[k];

        mtm[12 * (3 * j + 2) + (3 * k)]     += m1_2[j] * m1_0[k];
        mtm[12 * (3 * j + 2) + (3 * k + 1)] += m2_2[j] * m2_1[k];
        mtm[12 * (3 * j + 2) + (3 * k + 2)] += m1_2[j] * m1_2[k] + m2_2[j] * m2_2[k];
      }
    }
  }

  for (int r = 0; r < 12; r++) {
    for (int c = r + 1; c < 12; c++) {
      mtm[12 * c + r] = mtm[12 * r + c];
    }
  }

  // MtM 对称，可直接作为转置工作区。EPnP 只读取 U 的末四列，跳过 V 的累积。
  double d[12];
  double* ut = mtm;
  {
    // MtM 为 12x12 实对称矩阵，使用对称特征分解得到同一组奇异向量/奇异值，避免通用 Jacobi SVD 的重复扫描。
    Eigen::Matrix<double,12,12> Msym;
    for (int r = 0; r < 12; ++r)
      for (int c = 0; c < 12; ++c)
        Msym(r,c) = mtm[12*r + c];
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,12,12>> es(Msym);
    if (es.info() != Eigen::Success) return std::numeric_limits<double>::infinity();
    const auto& vals = es.eigenvalues();
    const auto& vecs = es.eigenvectors();
    for (int r = 0; r < 12; ++r) {
      d[r] = vals(11 - r);
      for (int c = 0; c < 12; ++c)
        ut[12*r + c] = vecs(c, 11 - r);
    }
  }

  double l_6x10[6 * 10], rho[6];
  DMat L_6x10 = {6, 10, l_6x10};
  DMat Rho = {6, 1, rho};

  compute_L_6x10(ut, l_6x10);
  compute_rho(rho);

  double betas[3][4] = {};
  find_betas_approx_1(&L_6x10, &Rho, betas[0]);
  find_betas_approx_2(&L_6x10, &Rho, betas[1]);
  find_betas_approx_3(&L_6x10, &Rho, betas[2]);
  double best = std::numeric_limits<double>::infinity();
  for (auto& beta : betas) {
    if (!std::isfinite(beta[0]) || !gauss_newton(&L_6x10, &Rho, beta)) continue;
    double candidate[3][3], translation[3];
    const double error = compute_R_and_t(ut,beta,candidate,translation);
    if (error < best) {
      copy_R_and_t(candidate,translation,R,t);
      best = error;
    }
  }
  return best;
}

void PnPsolver::copy_R_and_t(const double R_src[3][3], const double t_src[3],
            double R_dst[3][3], double t_dst[3])
{
  for(int i = 0; i < 3; i++) {
    for(int j = 0; j < 3; j++)
      R_dst[i][j] = R_src[i][j];
    t_dst[i] = t_src[i];
  }
}

double PnPsolver::dist2(const double * p1, const double * p2)
{
  return
    (p1[0] - p2[0]) * (p1[0] - p2[0]) +
    (p1[1] - p2[1]) * (p1[1] - p2[1]) +
    (p1[2] - p2[2]) * (p1[2] - p2[2]);
}

double PnPsolver::dot(const double * v1, const double * v2)
{
  return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

double PnPsolver::reprojection_error(const double R[3][3], const double t[3])
{
  double sum2 = 0.0;

  for(int i = 0; i < number_of_correspondences; i++) {
    double * pw = pws + 3 * i;
    double Xc = dot(R[0], pw) + t[0];
    double Yc = dot(R[1], pw) + t[1];
    const double z = dot(R[2], pw) + t[2];
    if (!(z > 0.) || !std::isfinite(z)) return std::numeric_limits<double>::infinity();
    double inv_Zc = 1.0 / z;
    double ue = uc + fu * Xc * inv_Zc;
    double ve = vc + fv * Yc * inv_Zc;
    double u = us[2 * i], v = us[2 * i + 1];

    sum2 += (u - ue) * (u - ue) + (v - ve) * (v - ve);
  }

  return sum2 / number_of_correspondences;
}

// 在最终内点上做一次左乘 Gauss-Newton 更新，平移增量用相机坐标表示。
bool PnPsolver::refine_planar_pose(const double R[3][3], const double t[3],
                                   double nextR[3][3], double nextT[3])
{
    double H[36] = {}, step[6] = {}, cost = 0.;
    for (int i = 0; i < number_of_correspondences; ++i) {
        const double* p = pws + 3*i;
        const double z = dot(R[2],p) + t[2];
        if (!(z > 0.)) return false;
        const double iz = 1./z;
        const double x = (dot(R[0],p) + t[0])*iz, y = (dot(R[1],p) + t[1])*iz;
        const double du = us[2*i] - (uc + fu*x), dv = us[2*i+1] - (vc + fv*y);
        cost += du*du + dv*dv;
        const double Ju[] = {-fu*x*y, fu*(1+x*x), -fu*y, fu*iz, 0., -fu*x*iz};
        const double Jv[] = {-fv*(1+y*y), fv*x*y, fv*x, 0., fv*iz, -fv*y*iz};
        for (int r = 0; r < 6; ++r) {
            step[r] += Ju[r]*du + Jv[r]*dv;
            for (int c = 0; c <= r; ++c)
                H[6*r+c] += Ju[r]*Ju[c] + Jv[r]*Jv[c];
        }
    }
    for (int r = 0; r < 6; ++r) {
        H[6*r+r] *= 1. + 1e-6;
        for (int c = 0; c < r; ++c) H[6*c+r] = H[6*r+c];
    }
    if (!mcv::linalg::LUSolve(H,6,6,step,1,1)) return false;
    for (double v : step) if (!std::isfinite(v)) return false;
    mcv::Mat dR;
    mcv::Rodrigues(mcv::Mat(3,1,MCV_64F,step),dR);
    for (int i = 0; i < 3; ++i) {
        const double* row = dR.ptr<double>(i);
        nextT[i] = dot(row,t) + step[3+i];
        for (int j = 0; j < 3; ++j)
            nextR[i][j] = row[0]*R[0][j] + row[1]*R[1][j] + row[2]*R[2][j];
    }
    return reprojection_error(nextR,nextT) < cost / number_of_correspondences;
}

void PnPsolver::estimate_R_and_t(double R[3][3], double t[3])
{
  double pc0[3], pw0[3];

  pc0[0] = pc0[1] = pc0[2] = 0.0;
  pw0[0] = pw0[1] = pw0[2] = 0.0;

  for(int i = 0; i < number_of_correspondences; i++) {
    const double * pc = pcs + 3 * i;
    const double * pw = pws + 3 * i;

    for(int j = 0; j < 3; j++) {
      pc0[j] += pc[j];
      pw0[j] += pw[j];
    }
  }
  for(int j = 0; j < 3; j++) {
    pc0[j] /= number_of_correspondences;
    pw0[j] /= number_of_correspondences;
  }

  double abt[3 * 3], abt_d[3], abt_u[3 * 3], abt_v[3 * 3];

  for(int k = 0; k < 9; k++) abt[k] = 0.0;
  for(int i = 0; i < number_of_correspondences; i++) {
    double * pc = pcs + 3 * i;
    double * pw = pws + 3 * i;

    for(int j = 0; j < 3; j++) {
      abt[3 * j    ] += (pc[j] - pc0[j]) * (pw[0] - pw0[0]);
      abt[3 * j + 1] += (pc[j] - pc0[j]) * (pw[1] - pw0[1]);
      abt[3 * j + 2] += (pc[j] - pc0[j]) * (pw[2] - pw0[2]);
    }
  }

  {
    // ABt = U * diag(D) * Vt：U 按行存放，V 为 Vt 的转置
    double ut_[3 * 3], vt_[3 * 3];
    SvdSquare(abt, 3, abt_d, ut_, vt_);
    for(int i = 0; i < 3; i++)
      for(int j = 0; j < 3; j++) {
        abt_u[3 * i + j] = ut_[3 * j + i];
        abt_v[3 * i + j] = vt_[3 * j + i];
      }
  }

  for(int i = 0; i < 3; i++)
    for(int j = 0; j < 3; j++)
      R[i][j] = dot(abt_u + 3 * i, abt_v + 3 * j);

  const double det =
    R[0][0] * R[1][1] * R[2][2] + R[0][1] * R[1][2] * R[2][0] + R[0][2] * R[1][0] * R[2][1] -
    R[0][2] * R[1][1] * R[2][0] - R[0][1] * R[1][0] * R[2][2] - R[0][0] * R[1][2] * R[2][1];

  if (det < 0) {
    // 反射时翻转最小奇异值对应的奇异方向。
    for (int i=0;i<3;++i)
      for (int j=0;j<3;++j)
        R[i][j] -= 2.*abt_u[3*i+2]*abt_v[3*j+2];
  }

  t[0] = pc0[0] - dot(R[0], pw0);
  t[1] = pc0[1] - dot(R[1], pw0);
  t[2] = pc0[2] - dot(R[2], pw0);
}

void PnPsolver::solve_for_sign(void)
{
  if (pcs[2] < 0.0) {
    for(int i = 0; i < 4; i++)
      for(int j = 0; j < 3; j++)
    ccs[i][j] = -ccs[i][j];

    for(int i = 0; i < number_of_correspondences; i++) {
      pcs[3 * i    ] = -pcs[3 * i];
      pcs[3 * i + 1] = -pcs[3 * i + 1];
      pcs[3 * i + 2] = -pcs[3 * i + 2];
    }
  }
}

double PnPsolver::compute_R_and_t(const double * ut, const double * betas,
                 double R[3][3], double t[3])
{
  compute_ccs(betas, ut);
  compute_pcs();

  solve_for_sign();

  estimate_R_and_t(R, t);

  return reprojection_error(R, t);
}

// betas10        = [B11 B12 B22 B13 B23 B33 B14 B24 B34 B44]
// betas_approx_1 = [B11 B12     B13         B14]

void PnPsolver::find_betas_approx_1(const DMat * L_6x10, const DMat * Rho,
                   double * betas)
{
  double l_6x4[6 * 4], b4[4];
  DMat L_6x4 = {6, 4, l_6x4};
  DMat B4 = {4, 1, b4};

  for(int i = 0; i < 6; i++) {
    dmSet(&L_6x4, i, 0, dmGet(L_6x10, i, 0));
    dmSet(&L_6x4, i, 1, dmGet(L_6x10, i, 1));
    dmSet(&L_6x4, i, 2, dmGet(L_6x10, i, 3));
    dmSet(&L_6x4, i, 3, dmGet(L_6x10, i, 6));
  }

  mcv::linalg::SolveSVD<double>(l_6x4, 6, 4, Rho->db, 1, b4);

  if (b4[0] == 0.) { betas[0] = std::numeric_limits<double>::quiet_NaN(); return; }
  if (b4[0] < 0) {
    betas[0] = sqrt(-b4[0]);
    betas[1] = -b4[1] / betas[0];
    betas[2] = -b4[2] / betas[0];
    betas[3] = -b4[3] / betas[0];
  } else {
    betas[0] = sqrt(b4[0]);
    betas[1] = b4[1] / betas[0];
    betas[2] = b4[2] / betas[0];
    betas[3] = b4[3] / betas[0];
  }
}

// betas10        = [B11 B12 B22 B13 B23 B33 B14 B24 B34 B44]
// betas_approx_2 = [B11 B12 B22                            ]

void PnPsolver::find_betas_approx_2(const DMat * L_6x10, const DMat * Rho,
                   double * betas)
{
  double l_6x3[6 * 3], b3[3];
  DMat L_6x3 = {6, 3, l_6x3};
  DMat B3 = {3, 1, b3};

  for(int i = 0; i < 6; i++) {
    dmSet(&L_6x3, i, 0, dmGet(L_6x10, i, 0));
    dmSet(&L_6x3, i, 1, dmGet(L_6x10, i, 1));
    dmSet(&L_6x3, i, 2, dmGet(L_6x10, i, 2));
  }

  mcv::linalg::SolveSVD<double>(l_6x3, 6, 3, Rho->db, 1, b3);

  if (b3[0] < 0) {
    betas[0] = sqrt(-b3[0]);
    betas[1] = (b3[2] < 0) ? sqrt(-b3[2]) : 0.0;
  } else {
    betas[0] = sqrt(b3[0]);
    betas[1] = (b3[2] > 0) ? sqrt(b3[2]) : 0.0;
  }

  if (b3[1] < 0) betas[0] = -betas[0];

  betas[2] = 0.0;
  betas[3] = 0.0;
}

// betas10        = [B11 B12 B22 B13 B23 B33 B14 B24 B34 B44]
// betas_approx_3 = [B11 B12 B22 B13 B23                    ]

void PnPsolver::find_betas_approx_3(const DMat * L_6x10, const DMat * Rho,
                   double * betas)
{
  double l_6x5[6 * 5], b5[5];
  DMat L_6x5 = {6, 5, l_6x5};
  DMat B5 = {5, 1, b5};

  for(int i = 0; i < 6; i++) {
    dmSet(&L_6x5, i, 0, dmGet(L_6x10, i, 0));
    dmSet(&L_6x5, i, 1, dmGet(L_6x10, i, 1));
    dmSet(&L_6x5, i, 2, dmGet(L_6x10, i, 2));
    dmSet(&L_6x5, i, 3, dmGet(L_6x10, i, 3));
    dmSet(&L_6x5, i, 4, dmGet(L_6x10, i, 4));
  }

  mcv::linalg::SolveSVD<double>(l_6x5, 6, 5, Rho->db, 1, b5);

  if (b5[0] < 0) {
    betas[0] = sqrt(-b5[0]);
    betas[1] = (b5[2] < 0) ? sqrt(-b5[2]) : 0.0;
  } else {
    betas[0] = sqrt(b5[0]);
    betas[1] = (b5[2] > 0) ? sqrt(b5[2]) : 0.0;
  }
  if (b5[1] < 0) betas[0] = -betas[0];
  if (betas[0] == 0.) { betas[0] = std::numeric_limits<double>::quiet_NaN(); return; }
  betas[2] = b5[3] / betas[0];
  betas[3] = 0.0;
}

void PnPsolver::compute_L_6x10(const double * ut, double * l_6x10)
{
  const double * v[4];

  v[0] = ut + 12 * 11;
  v[1] = ut + 12 * 10;
  v[2] = ut + 12 *  9;
  v[3] = ut + 12 *  8;

  double dv[4][6][3];

  for(int i = 0; i < 4; i++) {
    int a = 0, b = 1;
    for(int j = 0; j < 6; j++) {
      dv[i][j][0] = v[i][3 * a    ] - v[i][3 * b];
      dv[i][j][1] = v[i][3 * a + 1] - v[i][3 * b + 1];
      dv[i][j][2] = v[i][3 * a + 2] - v[i][3 * b + 2];

      b++;
      if (b > 3) {
    a++;
    b = a + 1;
      }
    }
  }

  for(int i = 0; i < 6; i++) {
    double * row = l_6x10 + 10 * i;

    row[0] =        dot(dv[0][i], dv[0][i]);
    row[1] = 2.0f * dot(dv[0][i], dv[1][i]);
    row[2] =        dot(dv[1][i], dv[1][i]);
    row[3] = 2.0f * dot(dv[0][i], dv[2][i]);
    row[4] = 2.0f * dot(dv[1][i], dv[2][i]);
    row[5] =        dot(dv[2][i], dv[2][i]);
    row[6] = 2.0f * dot(dv[0][i], dv[3][i]);
    row[7] = 2.0f * dot(dv[1][i], dv[3][i]);
    row[8] = 2.0f * dot(dv[2][i], dv[3][i]);
    row[9] =        dot(dv[3][i], dv[3][i]);
  }
}

void PnPsolver::compute_rho(double * rho)
{
  rho[0] = dist2(cws[0], cws[1]);
  rho[1] = dist2(cws[0], cws[2]);
  rho[2] = dist2(cws[0], cws[3]);
  rho[3] = dist2(cws[1], cws[2]);
  rho[4] = dist2(cws[1], cws[3]);
  rho[5] = dist2(cws[2], cws[3]);
}

void PnPsolver::compute_A_and_b_gauss_newton(const double * l_6x10, const double * rho,
                    double betas[4], DMat * A, DMat * b)
{
  // 预计算10个beta乘积
  const double b00 = betas[0]*betas[0], b01 = betas[0]*betas[1];
  const double b02 = betas[0]*betas[2], b03 = betas[0]*betas[3];
  const double b11 = betas[1]*betas[1], b12 = betas[1]*betas[2];
  const double b13 = betas[1]*betas[3], b22 = betas[2]*betas[2];
  const double b23 = betas[2]*betas[3], b33 = betas[3]*betas[3];

  for(int i = 0; i < 6; i++) {
    const double * rowL = l_6x10 + i * 10;
    double * rowA = A->db + i * 4;

    rowA[0] = 2 * rowL[0] * betas[0] +     rowL[1] * betas[1] +     rowL[3] * betas[2] +     rowL[6] * betas[3];
    rowA[1] =     rowL[1] * betas[0] + 2 * rowL[2] * betas[1] +     rowL[4] * betas[2] +     rowL[7] * betas[3];
    rowA[2] =     rowL[3] * betas[0] +     rowL[4] * betas[1] + 2 * rowL[5] * betas[2] +     rowL[8] * betas[3];
    rowA[3] =     rowL[6] * betas[0] +     rowL[7] * betas[1] +     rowL[8] * betas[2] + 2 * rowL[9] * betas[3];

    dmSet(b, i, 0, rho[i] -
       (
        rowL[0] * b00 +
        rowL[1] * b01 +
        rowL[2] * b11 +
        rowL[3] * b02 +
        rowL[4] * b12 +
        rowL[5] * b22 +
        rowL[6] * b03 +
        rowL[7] * b13 +
        rowL[8] * b23 +
        rowL[9] * b33
        ));
  }
}

bool PnPsolver::gauss_newton(const DMat * L_6x10, const DMat * Rho,
            double betas[4])
{
  const int iterations_number = PNP_GN_ITERS;

  double a[6*4], b[6], x[4];
  DMat A = {6, 4, a};
  DMat B = {6, 1, b};
  DMat X = {4, 1, x};

  for(int k = 0; k < iterations_number; k++) {
    compute_A_and_b_gauss_newton(L_6x10->db, Rho->db,
                 betas, &A, &B);
    if (!qr_solve(&A, &B, &X)) return false;

    for(int i = 0; i < 4; i++)
      betas[i] += x[i];
  }
  return true;
}

bool PnPsolver::qr_solve(DMat * A, DMat * b, DMat * X)
{
  const int nr = A->rows; // 最大6
  const int nc = A->cols; // 最大4
  // 使用固定大小栈分配
  double A1[6], A2[6];

  double * pA = A->db, * ppAkk = pA;
  for(int k = 0; k < nc; k++) {
    double eta = fabs(*ppAkk);
    for(int i = k + 1; i < nr; i++)
      eta = std::max(eta, fabs(ppAkk[(i - k) * nc]));

    if (!(eta > 0.) || !std::isfinite(eta)) return false;
    {
      double * ppAik = ppAkk, sum = 0.0, inv_eta = 1. / eta;
      for(int i = k; i < nr; i++) {
    *ppAik *= inv_eta;
    sum += *ppAik * *ppAik;
    ppAik += nc;
      }
      double sigma = sqrt(sum);
      if (*ppAkk < 0)
    sigma = -sigma;
      *ppAkk += sigma;
      A1[k] = sigma * *ppAkk;
      A2[k] = -eta * sigma;
      for(int j = k + 1; j < nc; j++) {
        double * row = ppAkk;
        double dotProduct = 0.0;
        for(int i = k; i < nr; i++) {
          dotProduct += *row * row[j - k];
          row += nc;
        }
        double tau = dotProduct / A1[k];
        row = ppAkk;
        for(int i = k; i < nr; i++) {
          row[j - k] -= tau * *row;
          row += nc;
        }
      }
    }
    ppAkk += nc + 1;
  }

  // b <- Qt b
  double * ppAjj = pA, * pb = b->db;
  for(int j = 0; j < nc; j++) {
    double * ppAij = ppAjj, tau = 0;
    for(int i = j; i < nr; i++)    {
      tau += *ppAij * pb[i];
      ppAij += nc;
    }
    tau /= A1[j];
    ppAij = ppAjj;
    for(int i = j; i < nr; i++) {
      pb[i] -= tau * *ppAij;
      ppAij += nc;
    }
    ppAjj += nc + 1;
  }

  // X = R-1 b
  double * pX = X->db;
  pX[nc - 1] = pb[nc - 1] / A2[nc - 1];
  for(int i = nc - 2; i >= 0; i--) {
    double * ppAij = pA + i * nc + (i + 1), sum = 0;

    for(int j = i + 1; j < nc; j++) {
      sum += *ppAij * pX[j];
      ppAij++;
    }
    pX[i] = (pb[i] - sum) / A2[i];
  }
  return true;
}

void PnPsolver::relative_error(double & rot_err, double & transl_err,
              const double Rtrue[3][3], const double ttrue[3],
              const double Rest[3][3],  const double test[3])
{
  double qtrue[4], qest[4];

  mat_to_quat(Rtrue, qtrue);
  mat_to_quat(Rest, qest);

  // 预计算分母平方和
  double norm_true_sq = qtrue[0]*qtrue[0] + qtrue[1]*qtrue[1] + qtrue[2]*qtrue[2] + qtrue[3]*qtrue[3];

  double diff1_sq = (qtrue[0]-qest[0])*(qtrue[0]-qest[0]) +
                    (qtrue[1]-qest[1])*(qtrue[1]-qest[1]) +
                    (qtrue[2]-qest[2])*(qtrue[2]-qest[2]) +
                    (qtrue[3]-qest[3])*(qtrue[3]-qest[3]);

  double diff2_sq = (qtrue[0]+qest[0])*(qtrue[0]+qest[0]) +
                    (qtrue[1]+qest[1])*(qtrue[1]+qest[1]) +
                    (qtrue[2]+qest[2])*(qtrue[2]+qest[2]) +
                    (qtrue[3]+qest[3])*(qtrue[3]+qest[3]);

  rot_err = sqrt(min(diff1_sq, diff2_sq) / norm_true_sq);

  double norm_t_sq = ttrue[0]*ttrue[0] + ttrue[1]*ttrue[1] + ttrue[2]*ttrue[2];
  double diff_t_sq = (ttrue[0]-test[0])*(ttrue[0]-test[0]) +
                     (ttrue[1]-test[1])*(ttrue[1]-test[1]) +
                     (ttrue[2]-test[2])*(ttrue[2]-test[2]);
  transl_err = sqrt(diff_t_sq / norm_t_sq);
}

void PnPsolver::mat_to_quat(const double R[3][3], double q[4])
{
  double tr = R[0][0] + R[1][1] + R[2][2];
  double n4;

  if (tr > 0.0f) {
    q[0] = R[1][2] - R[2][1];
    q[1] = R[2][0] - R[0][2];
    q[2] = R[0][1] - R[1][0];
    q[3] = tr + 1.0f;
    n4 = q[3];
  } else if ( (R[0][0] > R[1][1]) && (R[0][0] > R[2][2]) ) {
    q[0] = 1.0f + R[0][0] - R[1][1] - R[2][2];
    q[1] = R[1][0] + R[0][1];
    q[2] = R[2][0] + R[0][2];
    q[3] = R[1][2] - R[2][1];
    n4 = q[0];
  } else if (R[1][1] > R[2][2]) {
    q[0] = R[1][0] + R[0][1];
    q[1] = 1.0f + R[1][1] - R[0][0] - R[2][2];
    q[2] = R[2][1] + R[1][2];
    q[3] = R[2][0] - R[0][2];
    n4 = q[1];
  } else {
    q[0] = R[2][0] + R[0][2];
    q[1] = R[2][1] + R[1][2];
    q[2] = 1.0f + R[2][2] - R[0][0] - R[1][1];
    q[3] = R[0][1] - R[1][0];
    n4 = q[2];
  }
  double scale = 0.5f / double(sqrt(n4));

  q[0] *= scale;
  q[1] *= scale;
  q[2] *= scale;
  q[3] *= scale;
}

// 与 OpenCV 的 RANSACUpdateNumIters 相同：由当前内点率重估所需迭代数

bool PnPsolver::SolveEpnp(const vector<mcv::Point3f> &pts3d, const vector<mcv::Point2f> &pts2d, double R[3][3], double t[3])
{
    const int n = (int)pts3d.size();
    if(n < 4 || pts2d.size() != pts3d.size())
        return false;
    set_maximum_number_of_correspondences(n);
    reset_correspondences();
    for(int i = 0; i < n; i++)
        add_correspondence(pts3d[i].x, pts3d[i].y, pts3d[i].z, pts2d[i].x, pts2d[i].y);
    if (!std::isfinite(compute_pose(R,t))) return false;
    for(int i = 0; i < 3; i++) {
        if(!std::isfinite(t[i]))
            return false;
        for(int j = 0; j < 3; j++)
            if(!std::isfinite(R[i][j]))
                return false;
    }
    return true;
}

bool PnPsolver::SolveEpnpRansac(const vector<mcv::Point3f> &pts3d, const vector<mcv::Point2f> &pts2d, float reprojErr, int iterations,
                                double confidence, double R[3][3], double t[3], vector<int> &inliers)
{
    inliers.clear();
    const int count = (int)pts3d.size();
    if(count < 4 || pts2d.size() != pts3d.size())
        return false;

    const int modelPoints = (count == 4) ? 4 : 5;
    if (!(reprojErr >= 0) || !std::isfinite(reprojErr)) return false;
    const float thresh2 = reprojErr*reprojErr;
    auto classify = [&](const double Rm[3][3], const double tm[3], vector<uint8_t>& mask) {
        int goodCount = 0;
        for(int i = 0; i < count; i++) {
            const double X = pts3d[i].x, Y = pts3d[i].y, Z = pts3d[i].z;
            const double Xc = Rm[0][0] * X + Rm[0][1] * Y + Rm[0][2] * Z + tm[0];
            const double Yc = Rm[1][0] * X + Rm[1][1] * Y + Rm[1][2] * Z + tm[1];
            const double Zc = Rm[2][0] * X + Rm[2][1] * Y + Rm[2][2] * Z + tm[2];
            if(!(Zc > 0.0)) {
                mask[i] = 0;
                continue;
            }
            const double invZ = 1.0 / Zc;
            const float pu = (float)(fu * (Xc * invZ) + uc);
            const float pv = (float)(fv * (Yc * invZ) + vc);
            const float dx = pts2d[i].x - pu, dy = pts2d[i].y - pv;
            const float err = (float)((double)dx * dx + (double)dy * dy);
            const int f = err <= thresh2;
            mask[i] = (uint8_t)f;
            goodCount += f;
        }
        return goodCount;
    };
    vector<uint8_t> mask(count);
    auto finish = [&](int good) {
        if (good < modelPoints) return false;
        for (int i=0;i<count;++i) if (mask[i]) inliers.push_back(i);
        return true;
    };
    if (count == modelPoints) return SolveEpnp(pts3d,pts2d,R,t) && finish(classify(R,t,mask));
    mcv::Rng32 rng(~(uint64_t)0);

    vector<mcv::Point3f> s3(modelPoints);
    vector<mcv::Point2f> s2(modelPoints);
    vector<uint8_t> bestMask(count,0);
    int maxGoodCount = 0;
    int niters = std::max(iterations, 1);

    for(int iter = 0; iter < niters; iter++) {
        int idx[8];
        bool found = false;
        for(int attempt = 0; attempt < 10000 && !found; attempt++) {
            for(int i = 0; i < modelPoints; i++) {
                int k;
                for(k = (int)(rng.Next() % (unsigned)count);
                    std::find(idx, idx + i, k) != idx + i;
                    k = (int)(rng.Next() % (unsigned)count))
                {}
                idx[i] = k;
                s3[i] = pts3d[k];
                s2[i] = pts2d[k];
            }
            found = true;
        }
        if(!found)
            break;

        double Rm[3][3], tm[3];
        if(!SolveEpnp(s3, s2, Rm, tm))
            continue;

        // 重投影误差：先在 double 中投影并存为 float，再按 float 做差，误差平方为 float
        const int goodCount = classify(Rm,tm,mask);

        if(goodCount > std::max(maxGoodCount, modelPoints - 1)) {
            bestMask.swap(mask);
            maxGoodCount = goodCount;
            niters = RansacBudget(count,goodCount,modelPoints,confidence,niters);
        }
    }

    if(maxGoodCount <= 0)
        return false;

    // 内点集合上再求一次
    vector<mcv::Point3f> in3;
    vector<mcv::Point2f> in2;
    in3.reserve(maxGoodCount);
    in2.reserve(maxGoodCount);
    for(int i = 0; i < count; i++) {
        if(bestMask[i]) {
            in3.push_back(pts3d[i]);
            in2.push_back(pts2d[i]);
        }
    }
    if (!SolveEpnp(in3, in2, R, t)) return false;
    int good = classify(R,t,mask);
    // 复用 EPnP 的 PCA 控制点。最薄方向标准差低于主轴的 1% 才精化。
    if (maxGoodCount >= 6 && dist2(cws[0],cws[3]) < 1e-4*dist2(cws[0],cws[1])) {
        double nextR[3][3], nextT[3];
        if (refine_planar_pose(R,t,nextR,nextT)) {
            const int refined = classify(nextR,nextT,bestMask);
            if (refined < good) return finish(good);
            mask.swap(bestMask);
            good = refined;
            for (int i = 0; i < 3; ++i) {
                t[i] = nextT[i];
                std::copy(nextR[i],nextR[i]+3,R[i]);
            }
        }
    }
    return finish(good);
}

} // namespace ORB_SLAM2
