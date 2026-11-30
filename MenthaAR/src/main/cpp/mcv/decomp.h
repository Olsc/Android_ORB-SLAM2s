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

#ifndef MCV_DECOMP_H
#define MCV_DECOMP_H

#include <vector>

#include "mcv/mat.h"

namespace mcv
{

// 奇异值分解：a = u * diag(w) * vt。w 为 min(m,n) x 1；默认 u 为 m x min(m,n)、vt 为 min(m,n) x n，
// FULL_UV 时 u、vt 补全为方阵。输入矩阵不被修改（MODIFY_A 仅为兼容调用方的标志）
class SVD
{
public:
    enum Flags
    {
        MODIFY_A = 1,
        NO_UV = 2,
        FULL_UV = 4
    };

    static void compute(const Mat& a, Mat& w, Mat& u, Mat& vt, int flags = 0);
};

inline void SVDecomp(const Mat& src, Mat& w, Mat& u, Mat& vt, int flags = 0)
{
    SVD::compute(src, w, u, vt, flags);
}

// 对称矩阵特征分解：evals 为 n x 1（降序），evects 每行一个特征向量
bool eigen(const Mat& src, Mat& evals, Mat& evects);

// 旋转向量 <-> 旋转矩阵（3x1/1x3 与 3x3，float 或 double，不含雅可比）
void Rodrigues(const Mat& src, Mat& dst);

// 去畸变并重新投影：输入像素坐标 n 个点（x,y 交错的 float 数组），内参 K（3x3）、畸变系数 4/5/8/12 个、
// 新内参 P（3x3，可空表示不重投影，输出为归一化坐标）。畸变补偿用固定 5 次迭代（与 OpenCV 默认一致）
void UndistortPoints(const float* xy, int n, const Mat& K, const Mat& dist, const Mat& P, float* out);

}

#endif
