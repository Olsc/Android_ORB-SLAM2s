/**
 * Copyright (C) 2025-2026 Olsc <OlscStudio@outlook.com>
 *
 * This file is part of the Android ORB-SLAM2s project (a fork of ORB-SLAM2).
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

// 本文件须以 -ffp-contract=off 编译。其中旋转向量转换与去畸变迭代的公式移植自 OpenCV
// （Apache-2.0，Copyright (C) 2000-2022, Intel Corporation, Willow Garage Inc., Itseez Inc. and OpenCV Foundation）

#include "mcv/decomp.h"

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "mcv/linalg.h"

namespace mcv
{

namespace
{

template <typename T>
void SvdTyped(const Mat& a, Mat& w, Mat& u, Mat& vt, int flags)
{
    Mat c = a.isContinuous() ? a : a.clone();
    std::vector<T> mw, mu, mvt;
    int f = 0;
    if (flags & SVD::NO_UV) f |= linalg::kSvdNoUV;
    if (flags & SVD::FULL_UV) f |= linalg::kSvdFullUV;
    linalg::Svd<T>(c.ptr<T>(), a.rows, a.cols, f, mw, mu, mvt);
    const int nm = std::min(a.rows, a.cols);
    w.create(nm, 1, a.flags);
    std::copy(mw.begin(), mw.end(), w.ptr<T>());
    if (flags & SVD::NO_UV)
    {
        u.release();
        vt.release();
        return;
    }
    const bool full = (flags & SVD::FULL_UV) != 0;
    const int ucols = full ? a.rows : nm;
    const int vrows = full ? a.cols : nm;
    // 转置输入（m < n）时 Svd 给出的 u 为 m x m、vt 为 (full ? n : m) x n，与上面的尺寸一致
    u.create(a.rows, ucols, a.flags);
    vt.create(vrows, a.cols, a.flags);
    std::copy(mu.begin(), mu.begin() + (size_t)a.rows * ucols, u.ptr<T>());
    std::copy(mvt.begin(), mvt.begin() + (size_t)vrows * a.cols, vt.ptr<T>());
}

template <typename T>
void RodriguesVecToMat(const Mat& src, Mat& dst)
{
    const int sstep = src.rows > 1 ? (int)src.step1() : 1;
    const T* sp = src.ptr<T>();
    double rx = sp[0], ry = sp[sstep], rz = sp[sstep * 2];
    const double theta = std::sqrt(rx * rx + ry * ry + rz * rz);
    double R[9];
    if (theta < DBL_EPSILON)
    {
        R[0] = 1; R[1] = 0; R[2] = 0;
        R[3] = 0; R[4] = 1; R[5] = 0;
        R[6] = 0; R[7] = 0; R[8] = 1;
    }
    else
    {
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        const double c1 = 1. - c;
        const double itheta = theta ? 1. / theta : 0.;
        rx *= itheta;
        ry *= itheta;
        rz *= itheta;
        const double rrt[9] = {rx * rx, rx * ry, rx * rz, rx * ry, ry * ry, ry * rz, rx * rz, ry * rz, rz * rz};
        const double rx_[9] = {0, -rz, ry, rz, 0, -rx, -ry, rx, 0};
        const double eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        for (int k = 0; k < 9; ++k)
            R[k] = c * eye[k] + c1 * rrt[k] + s * rx_[k];
    }
    dst.create(3, 3, src.flags);
    T* dp = dst.ptr<T>();
    for (int k = 0; k < 9; ++k)
        dp[k] = (T)R[k];
}

template <typename T>
void RodriguesMatToVec(const Mat& src, Mat& dst)
{
    double R[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            R[i * 3 + j] = src.at<T>(i, j);
    for (int k = 0; k < 9; ++k)
        if (!(R[k] >= -100 && R[k] <= 100))
        {
            dst.create(3, 1, src.flags);
            dst.setTo(Scalar(0));
            return;
        }
    // 取最近的正交矩阵：R = U * Vt
    std::vector<double> w, u, vt;
    linalg::Svd<double>(R, 3, 3, 0, w, u, vt);
    double Q[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            double s = 0;
            for (int k = 0; k < 3; ++k)
                s += u[i * 3 + k] * vt[k * 3 + j];
            Q[i * 3 + j] = s;
        }
    double rx = Q[7] - Q[5], ry = Q[2] - Q[6], rz = Q[3] - Q[1];
    const double s = std::sqrt((rx * rx + ry * ry + rz * rz) * 0.25);
    double c = (Q[0] + Q[4] + Q[8] - 1) * 0.5;
    c = c > 1. ? 1. : c < -1. ? -1. : c;
        double theta = std::atan2(s, c);
    if (s < 1e-5)
    {
        if (c > 0)
            {
                const double k = .5 + s*s/12.;
                rx *= k; ry *= k; rz *= k;
            }
        else
        {
            double t = (Q[0] + 1) * 0.5;
            rx = std::sqrt(std::max(t, 0.));
            t = (Q[4] + 1) * 0.5;
            ry = std::sqrt(std::max(t, 0.)) * (Q[1] < 0 ? -1. : 1.);
            t = (Q[8] + 1) * 0.5;
            rz = std::sqrt(std::max(t, 0.)) * (Q[2] < 0 ? -1. : 1.);
            if (std::fabs(rx) < std::fabs(ry) && std::fabs(rx) < std::fabs(rz) && (Q[5] > 0) != (ry * rz > 0))
                rz = -rz;
            theta /= std::sqrt(rx * rx + ry * ry + rz * rz);
            rx *= theta;
            ry *= theta;
            rz *= theta;
        }
    }
    else
    {
        const double vth = 1 / (2 * s);
        const double k = vth * theta;
        rx *= k;
        ry *= k;
        rz *= k;
    }
    dst.create(3, 1, src.flags);
    T* dp = dst.ptr<T>();
    dp[0] = (T)rx;
    dp[1] = (T)ry;
    dp[2] = (T)rz;
}

}

void SVD::compute(const Mat& a, Mat& w, Mat& u, Mat& vt, int flags)
{
    if (a.empty() || a.channels() != 1 || (a.depth() != MCV_32F && a.depth() != MCV_64F))
        throw Exception("SVD: 需要 float/double 单通道矩阵");
    if (a.depth() == MCV_32F)
        SvdTyped<float>(a, w, u, vt, flags);
    else
        SvdTyped<double>(a, w, u, vt, flags);
}

bool eigen(const Mat& src, Mat& evals, Mat& evects)
{
    if (src.empty() || src.rows != src.cols || src.channels() != 1 || (src.depth() != MCV_32F && src.depth() != MCV_64F))
        throw Exception("eigen: 需要 float/double 方阵");
    const int n = src.rows;
    Mat c = src.isContinuous() ? src : src.clone();
    evals.create(n, 1, src.flags);
    evects.create(n, n, src.flags);
    if (src.depth() == MCV_32F)
        return linalg::SymEigen<float>(c.ptr<float>(), n, evals.ptr<float>(), evects.ptr<float>());
    return linalg::SymEigen<double>(c.ptr<double>(), n, evals.ptr<double>(), evects.ptr<double>());
}

void Rodrigues(const Mat& src, Mat& dst)
{
    const bool vec = (src.rows == 3 && src.cols == 1) || (src.rows == 1 && src.cols == 3);
    const bool mat = src.rows == 3 && src.cols == 3;
    if (src.channels() != 1 || !(vec || mat) || (src.depth() != MCV_32F && src.depth() != MCV_64F))
        throw Exception("Rodrigues: 输入必须是 3x1/1x3 旋转向量或 3x3 旋转矩阵（float/double）");
    if (vec)
    {
        if (src.depth() == MCV_32F) RodriguesVecToMat<float>(src, dst);
        else RodriguesVecToMat<double>(src, dst);
    }
    else
    {
        if (src.depth() == MCV_32F) RodriguesMatToVec<float>(src, dst);
        else RodriguesMatToVec<double>(src, dst);
    }
}

void UndistortPoints(const float* xy, int n, const Mat& K, const Mat& dist, const Mat& P, float* out)
{
    if (K.rows != 3 || K.cols != 3 || K.channels() != 1)
        throw Exception("UndistortPoints: 内参必须是 3x3");
    double A[3][3], k[14] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    Mat Kd;
    K.convertTo(Kd, MCV_64F);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            A[i][j] = Kd.at<double>(i, j);

    const bool haveDist = !dist.empty();
    if (haveDist)
    {
        const int cnt = dist.rows * dist.cols;
        if (!(dist.rows == 1 || dist.cols == 1) || (cnt != 4 && cnt != 5 && cnt != 8 && cnt != 12))
            throw Exception("UndistortPoints: 畸变系数个数必须是 4/5/8/12（不支持倾斜模型）");
        Mat dd;
        dist.convertTo(dd, MCV_64F);
        for (int i = 0; i < cnt; ++i)
            k[i] = dd.ptr<double>()[i];
    }

    double RR[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const bool haveP = !P.empty();
    if (haveP)
    {
        Mat Pd;
        P.colRange(0, 3).convertTo(Pd, MCV_64F);
        double t[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
            {
                double s = 0;
                for (int q = 0; q < 3; ++q)
                    s += Pd.at<double>(i, q) * RR[q][j];
                t[i][j] = s;
            }
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                RR[i][j] = t[i][j];
    }

    const double fx = A[0][0], fy = A[1][1], ifx = 1. / fx, ify = 1. / fy, cx = A[0][2], cy = A[1][2];
    for (int i = 0; i < n; ++i)
    {
        double x = xy[2 * i], y = xy[2 * i + 1], x0 = 0, y0 = 0;
        const double u = x, v = y;
        x = (x - cx) * ifx;
        y = (y - cy) * ify;

        if (haveDist)
        {
            x0 = x;
            y0 = y;
            // 固定 5 次阻尼因子为 1 的不动点迭代
            for (int j = 0; j < 5; ++j)
            {
                const double r2 = x * x + y * y;
                const double icdist = (1 + ((k[7] * r2 + k[6]) * r2 + k[5]) * r2) / (1 + ((k[4] * r2 + k[1]) * r2 + k[0]) * r2);
                if (icdist < 0)
                {
                    x = (u - cx) * ifx;
                    y = (v - cy) * ify;
                    break;
                }
                const double deltaX = 2 * k[2] * x * y + k[3] * (r2 + 2 * x * x) + k[8] * r2 + k[9] * r2 * r2;
                const double deltaY = k[2] * (r2 + 2 * y * y) + 2 * k[3] * x * y + k[10] * r2 + k[11] * r2 * r2;
                x = (1. - 1.) * x + 1. * (x0 - deltaX) * icdist;
                y = (1. - 1.) * y + 1. * (y0 - deltaY) * icdist;
            }
        }

        if (haveP)
        {
            const double xx = RR[0][0] * x + RR[0][1] * y + RR[0][2];
            const double yy = RR[1][0] * x + RR[1][1] * y + RR[1][2];
            const double ww = 1. / (RR[2][0] * x + RR[2][1] * y + RR[2][2]);
            x = xx * ww;
            y = yy * ww;
        }
        out[2 * i] = (float)x;
        out[2 * i + 1] = (float)y;
    }
}

}