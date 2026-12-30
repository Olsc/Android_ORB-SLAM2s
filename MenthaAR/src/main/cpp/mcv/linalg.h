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

// 小矩阵线性代数：Jacobi SVD、对称特征分解、SVD 回代、LU、行列式、求逆与求解。
// 算法、迭代顺序、符号约定与阈值移植自 OpenCV（Apache-2.0，Copyright (C) 2000-2022, Intel Corporation, Willow Garage Inc.,
// Itseez Inc. and OpenCV Foundation）的 modules/core/src/lapack.* 与 matrix_decomp.cpp，改为不依赖 OpenCV 的标量实现；
// 数值核心文件须以关闭浮点乘加融合（-ffp-contract=off）编译，使各平台结果一致。
// 所有矩阵均为行主序，步长以元素个数计。

#ifndef MCV_LINALG_H
#define MCV_LINALG_H

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace mcv
{

// 与 OpenCV 的 RNG 同一线性同余：用于 SVD 补全零奇异值对应的左奇异向量
class Rng32
{
public:
    explicit Rng32(uint64_t state) : mState(state) {}
    unsigned Next()
    {
        mState = (uint64_t)(unsigned)mState * 4164903690U + (unsigned)(mState >> 32);
        return (unsigned)mState;
    }

private:
    uint64_t mState;
};

namespace linalg
{

template <typename T>
inline T Hypot(T a, T b)
{
    a = std::abs(a);
    b = std::abs(b);
    if (a > b)
    {
        b /= a;
        return a * std::sqrt(1 + b * b);
    }
    if (b > 0)
    {
        a /= b;
        return b * std::sqrt(1 + a * a);
    }
    return 0;
}

// 单边 Jacobi SVD。At 为 n 行、每行 m 个元素（即 A 的转置），W 输出 n 个奇异值（降序），
// Vt 可为空以跳过右奇异向量的累积。n1 > 0 时仍将左奇异向量写入 At 的前 n1 行。
template <typename T>
void JacobiSVD(T* At, size_t astep, T* W_out, T* Vt, size_t vstep, int m, int n, int n1, double minval, T eps)
{
    std::vector<double> Wbuf((size_t)n);
    double* W = Wbuf.data();
    int i, j, k, iter, max_iter = std::max(m, 30);
    T c, s;
    double sd;

    for (i = 0; i < n; i++)
    {
        T* Ai = At + i * astep;
        sd = 0;
        for (k = 0; k < m; k++)
            sd += (double)Ai[k] * (double)Ai[k];
        W[i] = sd;

        if (Vt)
        {
            for (k = 0; k < n; k++)
                Vt[i * vstep + k] = 0;
            Vt[i * vstep + i] = 1;
        }
    }

    for (iter = 0; iter < max_iter; iter++)
    {
        bool changed = false;

        for (i = 0; i < n - 1; i++)
            for (j = i + 1; j < n; j++)
            {
                T *Ai = At + i * astep, *Aj = At + j * astep;
                double a = W[i], p = 0, b = W[j];

                for (k = 0; k < m; k++)
                    p += (double)Ai[k] * (double)Aj[k];

                if (std::abs(p) <= eps * std::sqrt((double)a * b))
                    continue;

                p *= 2;
                double beta = a - b, gamma = Hypot((double)p, beta);
                if (beta < 0)
                {
                    double delta = (gamma - beta) * 0.5;
                    s = (T)std::sqrt(delta / gamma);
                    c = (T)(p / (gamma * s * 2));
                }
                else
                {
                    c = (T)std::sqrt((gamma + beta) / (gamma * 2));
                    s = (T)(p / (gamma * c * 2));
                }

                a = b = 0;
                for (k = 0; k < m; k++)
                {
                    T t0 = c * Ai[k] + s * Aj[k];
                    T t1 = -s * Ai[k] + c * Aj[k];
                    Ai[k] = t0;
                    Aj[k] = t1;
                    a += (double)t0 * t0;
                    b += (double)t1 * t1;
                }
                W[i] = a;
                W[j] = b;

                changed = true;

                if (Vt)
                {
                    T *Vi = Vt + i * vstep, *Vj = Vt + j * vstep;
                    for (k = 0; k < n; k++)
                    {
                        T t0 = c * Vi[k] + s * Vj[k];
                        T t1 = -s * Vi[k] + c * Vj[k];
                        Vi[k] = t0;
                        Vj[k] = t1;
                    }
                }
            }
        if (!changed)
            break;
    }

    for (i = 0; i < n; i++)
    {
        T* Ai = At + i * astep;
        sd = 0;
        for (k = 0; k < m; k++)
            sd += (double)Ai[k] * (double)Ai[k];
        W[i] = std::sqrt(sd);
    }

    for (i = 0; i < n - 1; i++)
    {
        j = i;
        for (k = i + 1; k < n; k++)
        {
            if (W[j] < W[k])
                j = k;
        }
        if (i != j)
        {
            std::swap(W[i], W[j]);
            if (n1 > 0)
                for (k = 0; k < m; k++)
                    std::swap(At[i * astep + k], At[j * astep + k]);
            if (Vt)
            {
                for (k = 0; k < n; k++)
                    std::swap(Vt[i * vstep + k], Vt[j * vstep + k]);
            }
        }
    }

    for (i = 0; i < n; i++)
        W_out[i] = (T)W[i];

    if (n1 == 0)
        return;

    Rng32 rng(0x12345678);
    for (i = 0; i < n1; i++)
    {
        sd = i < n ? W[i] : 0;

        for (int ii = 0; ii < 100 && sd <= minval; ii++)
        {
            // 零奇异值：生成随机向量，投影掉已得的左奇异向量后归一化，作为对应的左奇异向量
            const T val0 = (T)(1. / m);
            for (k = 0; k < m; k++)
            {
                T val = (rng.Next() & 256) != 0 ? val0 : -val0;
                At[i * astep + k] = val;
            }
            for (iter = 0; iter < 2; iter++)
            {
                for (j = 0; j < i; j++)
                {
                    sd = 0;
                    for (k = 0; k < m; k++)
                        sd += At[i * astep + k] * At[j * astep + k];
                    T asum = 0;
                    for (k = 0; k < m; k++)
                    {
                        T t = (T)(At[i * astep + k] - sd * At[j * astep + k]);
                        At[i * astep + k] = t;
                        asum += std::abs(t);
                    }
                    asum = asum > eps * 100 ? 1 / asum : 0;
                    for (k = 0; k < m; k++)
                        At[i * astep + k] *= asum;
                }
            }
            sd = 0;
            for (k = 0; k < m; k++)
            {
                T t = At[i * astep + k];
                sd += (double)t * t;
            }
            sd = std::sqrt(sd);
        }

        s = (T)(sd > minval ? 1 / sd : 0.);
        for (k = 0; k < m; k++)
            At[i * astep + k] *= s;
    }
}

inline void JacobiSVD(float* At, size_t astep, float* W, float* Vt, size_t vstep, int m, int n, int n1)
{
    JacobiSVD<float>(At, astep, W, Vt, vstep, m, n, n1, FLT_MIN, FLT_EPSILON * 2);
}

inline void JacobiSVD(double* At, size_t astep, double* W, double* Vt, size_t vstep, int m, int n, int n1)
{
    JacobiSVD<double>(At, astep, W, Vt, vstep, m, n, n1, DBL_MIN, DBL_EPSILON * 10);
}

enum SvdFlags
{
    kSvdModifyA = 1,   // 允许改写输入（本实现总是在副本上计算，保留以对应调用方的标志）
    kSvdNoUV = 2,      // 只要奇异值
    kSvdFullUV = 4     // U、Vt 补全为方阵
};

// 行主序 m x n 矩阵 a 的 SVD：a = u * diag(w) * vt。
// w 长度 min(m,n)；u 为 m x (full ? m : min(m,n))；vt 为 (full ? n : min(m,n)) x n（NoUV 时不输出）。
template <typename T>
void Svd(const T* a, int m, int n, int flags, std::vector<T>& w, std::vector<T>& u, std::vector<T>& vt)
{
    const bool noUV = (flags & kSvdNoUV) != 0;
    const bool fullUV = !noUV && (flags & kSvdFullUV) != 0;
    int mm = m, nn = n;
    bool at = false;
    if (mm < nn)
    {
        std::swap(mm, nn);
        at = true;
    }

    const int urows = fullUV ? mm : nn;
    // temp_a 为 urows 行、每行 mm 个元素（前 nn 行存放 A 的列），temp_v 为 nn x nn
    std::vector<T> tempA((size_t)urows * mm, (T)0);
    std::vector<T> tempV(noUV ? 0 : (size_t)nn * nn);
    std::vector<T> tempW((size_t)nn);

    if (!at)
    {
        for (int i = 0; i < mm; ++i)
            for (int j = 0; j < nn; ++j)
                tempA[(size_t)j * mm + i] = a[(size_t)i * n + j];
    }
    else
    {
        for (int i = 0; i < nn; ++i)
            for (int j = 0; j < mm; ++j)
                tempA[(size_t)i * mm + j] = a[(size_t)i * n + j];
    }

    JacobiSVD(tempA.data(), (size_t)mm, tempW.data(), noUV ? (T*)0 : tempV.data(), (size_t)nn, mm, nn, noUV ? 0 : urows);

    w.assign(tempW.begin(), tempW.end());
    if (noUV)
    {
        u.clear();
        vt.clear();
        return;
    }
    if (!at)
    {
        // u = transpose(temp_u)：m x urows；vt = temp_v：nn x nn
        u.assign((size_t)mm * urows, (T)0);
        for (int i = 0; i < urows; ++i)
            for (int j = 0; j < mm; ++j)
                u[(size_t)j * urows + i] = tempA[(size_t)i * mm + j];
        vt = tempV;
    }
    else
    {
        // u = transpose(temp_v)：m(=nn) x nn；vt = temp_u：urows x n(=mm)
        u.assign((size_t)nn * nn, (T)0);
        for (int i = 0; i < nn; ++i)
            for (int j = 0; j < nn; ++j)
                u[(size_t)j * nn + i] = tempV[(size_t)i * nn + j];
        vt.assign(tempA.begin(), tempA.begin() + (size_t)urows * mm);
    }
}

// x = V * inv(diag(w)) * U^T * b。u 为 m 行、vt 为 n 列；b 为 m x nb（null 时视为单位矩阵，即求伪逆，nb = m）；输出 x 为 n x nb。
// uT、vT 表示 u、v 以转置形式存放（与 OpenCV 的 SVBkSb 参数约定一致）。
template <typename T>
void SvdBackSubst(int m, int n, const T* w, int incw, const T* u, int ldu, bool uT, const T* v, int ldv, bool vT,
                  const T* b, int ldb, int nb, T* x, int ldx, T eps)
{
    double threshold = 0;
    const int udelta0 = uT ? ldu : 1, udelta1 = uT ? 1 : ldu;
    const int vdelta0 = vT ? ldv : 1, vdelta1 = vT ? 1 : ldv;
    const int nm = std::min(m, n);

    if (!b)
        nb = m;
    std::vector<double> buffer((size_t)std::max(nb, 1));

    for (int i = 0; i < n; i++)
        for (int j = 0; j < nb; j++)
            x[(size_t)i * ldx + j] = 0;

    for (int i = 0; i < nm; i++)
        threshold += w[(size_t)i * incw];
    threshold *= eps;

    for (int i = 0; i < nm; i++, u += udelta0, v += vdelta0)
    {
        double wi = w[(size_t)i * incw];
        if ((double)std::abs(wi) <= threshold)
            continue;
        wi = 1 / wi;

        if (nb == 1)
        {
            double s = 0;
            if (b)
                for (int j = 0; j < m; j++)
                    s += u[(size_t)j * udelta1] * b[(size_t)j * ldb];
            else
                s = u[0];
            s *= wi;

            for (int j = 0; j < n; j++)
                x[(size_t)j * ldx] = (T)(x[(size_t)j * ldx] + s * v[(size_t)j * vdelta1]);
        }
        else
        {
            if (b)
            {
                for (int j = 0; j < nb; j++)
                    buffer[j] = 0;
                // buffer += u 的一列加权累加 b 的各行（乘积以 T 精度计算后再累加到 double，与 OpenCV 一致）
                for (int r = 0; r < m; r++)
                {
                    const T sc = u[(size_t)r * udelta1];
                    const T* br = b + (size_t)r * ldb;
                    for (int j = 0; j < nb; j++)
                        buffer[j] = buffer[j] + (double)(sc * br[j]);
                }
                for (int j = 0; j < nb; j++)
                    buffer[j] *= wi;
            }
            else
            {
                for (int j = 0; j < nb; j++)
                    buffer[j] = u[(size_t)j * udelta1] * wi;
            }
            // x += v_col * buffer
            for (int r = 0; r < n; r++)
            {
                const double sc = v[(size_t)r * vdelta1];
                T* xr = x + (size_t)r * ldx;
                for (int j = 0; j < nb; j++)
                    xr[j] = (T)(xr[j] + sc * buffer[j]);
            }
        }
    }
}

// 对称矩阵的 Jacobi 特征分解：a 为 n x n（会被破坏），w 输出特征值（降序），v（可为空）输出 n x n，每行一个特征向量
template <typename T>
bool JacobiEigen(T* A, size_t astep, T* W, T* V, size_t vstep, int n)
{
    const T eps = std::numeric_limits<T>::epsilon();
    int i, j, k, m;

    if (V)
    {
        for (i = 0; i < n; i++)
        {
            for (j = 0; j < n; j++)
                V[i * vstep + j] = (T)0;
            V[i * vstep + i] = (T)1;
        }
    }

    int iters, maxIters = n * n * 30;

    std::vector<int> ind((size_t)n * 2);
    int* indR = ind.data();
    int* indC = indR + n;
    T mv = (T)0;

    for (k = 0; k < n; k++)
    {
        W[k] = A[(astep + 1) * k];
        if (k < n - 1)
        {
            for (m = k + 1, mv = std::abs(A[astep * k + m]), i = k + 2; i < n; i++)
            {
                T val = std::abs(A[astep * k + i]);
                if (mv < val)
                    mv = val, m = i;
            }
            indR[k] = m;
        }
        if (k > 0)
        {
            for (m = 0, mv = std::abs(A[k]), i = 1; i < k; i++)
            {
                T val = std::abs(A[astep * i + k]);
                if (mv < val)
                    mv = val, m = i;
            }
            indC[k] = m;
        }
    }

    if (n > 1)
        for (iters = 0; iters < maxIters; iters++)
        {
            // 找主元 (k, l)
            for (k = 0, mv = std::abs(A[indR[0]]), i = 1; i < n - 1; i++)
            {
                T val = std::abs(A[astep * i + indR[i]]);
                if (mv < val)
                    mv = val, k = i;
            }
            int l = indR[k];
            for (i = 1; i < n; i++)
            {
                T val = std::abs(A[astep * indC[i] + i]);
                if (mv < val)
                    mv = val, k = indC[i], l = i;
            }

            T p = A[astep * k + l];
            if (std::abs(p) <= eps)
                break;
            T y = (T)((W[l] - W[k]) * 0.5);
            T t = std::abs(y) + Hypot(p, y);
            T s = Hypot(p, t);
            T c = t / s;
            s = p / s;
            t = (p / t) * p;
            if (y < 0)
                s = -s, t = -t;
            A[astep * k + l] = 0;

            W[k] -= t;
            W[l] += t;

            T a0, b0;

#define MCV_ROTATE(v0, v1) a0 = v0, b0 = v1, v0 = a0 * c - b0 * s, v1 = a0 * s + b0 * c

            for (i = 0; i < k; i++)
                MCV_ROTATE(A[astep * i + k], A[astep * i + l]);
            for (i = k + 1; i < l; i++)
                MCV_ROTATE(A[astep * k + i], A[astep * i + l]);
            for (i = l + 1; i < n; i++)
                MCV_ROTATE(A[astep * k + i], A[astep * l + i]);

            if (V)
                for (i = 0; i < n; i++)
                    MCV_ROTATE(V[vstep * k + i], V[vstep * l + i]);

#undef MCV_ROTATE

            for (j = 0; j < 2; j++)
            {
                int idx = j == 0 ? k : l;
                if (idx < n - 1)
                {
                    for (m = idx + 1, mv = std::abs(A[astep * idx + m]), i = idx + 2; i < n; i++)
                    {
                        T val = std::abs(A[astep * idx + i]);
                        if (mv < val)
                            mv = val, m = i;
                    }
                    indR[idx] = m;
                }
                if (idx > 0)
                {
                    for (m = 0, mv = std::abs(A[idx]), i = 1; i < idx; i++)
                    {
                        T val = std::abs(A[astep * i + idx]);
                        if (mv < val)
                            mv = val, m = i;
                    }
                    indC[idx] = m;
                }
            }
        }

    for (k = 0; k < n - 1; k++)
    {
        m = k;
        for (i = k + 1; i < n; i++)
        {
            if (W[m] < W[i])
                m = i;
        }
        if (k != m)
        {
            std::swap(W[m], W[k]);
            if (V)
                for (i = 0; i < n; i++)
                    std::swap(V[vstep * m + i], V[vstep * k + i]);
        }
    }

    return true;
}

// 对称矩阵特征分解（行主序 n x n）：evals 降序，evecs 每行一个特征向量（可传空指针）
template <typename T>
bool SymEigen(const T* a, int n, T* evals, T* evecs)
{
    std::vector<T> tmp(a, a + (size_t)n * n);
    return JacobiEigen<T>(tmp.data(), (size_t)n, evals, evecs, (size_t)n, n);
}

// 部分主元 LU：A 被改写为 LU 分解，b（可空，m x n）同步消元并回代为解；返回 +1/-1 的置换符号，奇异时返回 0
template <typename T>
int LUSolve(T* A, size_t astep, int m, T* b, size_t bstep, int n, T eps)
{
    int i, j, k, p = 1;
    for (i = 0; i < m; i++)
    {
        k = i;
        for (j = i + 1; j < m; j++)
            if (std::abs(A[j * astep + i]) > std::abs(A[k * astep + i]))
                k = j;

        if (std::abs(A[k * astep + i]) < eps)
            return 0;

        if (k != i)
        {
            for (j = i; j < m; j++)
                std::swap(A[i * astep + j], A[k * astep + j]);
            if (b)
                for (j = 0; j < n; j++)
                    std::swap(b[i * bstep + j], b[k * bstep + j]);
            p = -p;
        }

        T d = -1 / A[i * astep + i];

        for (j = i + 1; j < m; j++)
        {
            T alpha = A[j * astep + i] * d;

            for (k = i + 1; k < m; k++)
                A[j * astep + k] += alpha * A[i * astep + k];

            if (b)
                for (k = 0; k < n; k++)
                    b[j * bstep + k] += alpha * b[i * bstep + k];
        }
    }

    if (b)
    {
        for (i = m - 1; i >= 0; i--)
            for (j = 0; j < n; j++)
            {
                T s = b[i * bstep + j];
                for (k = i + 1; k < m; k++)
                    s -= A[i * astep + k] * b[k * bstep + j];
                b[i * bstep + j] = s / A[i * astep + i];
            }
    }

    return p;
}

inline int LUSolve(float* A, size_t astep, int m, float* b, size_t bstep, int n)
{
    return LUSolve<float>(A, astep, m, b, bstep, n, FLT_EPSILON * 10);
}

inline int LUSolve(double* A, size_t astep, int m, double* b, size_t bstep, int n)
{
    return LUSolve<double>(A, astep, m, b, bstep, n, DBL_EPSILON * 100);
}

// 行列式（行主序方阵，n 任意；n <= 3 用闭式，其余用 LU）
template <typename T>
double Determinant(const T* m, int n)
{
#define MCV_M(y, x) m[(size_t)(y) * n + (x)]
    if (n == 1)
        return MCV_M(0, 0);
    if (n == 2)
        return (double)MCV_M(0, 0) * MCV_M(1, 1) - (double)MCV_M(0, 1) * MCV_M(1, 0);
    if (n == 3)
        return MCV_M(0, 0) * ((double)MCV_M(1, 1) * MCV_M(2, 2) - (double)MCV_M(1, 2) * MCV_M(2, 1)) -
               MCV_M(0, 1) * ((double)MCV_M(1, 0) * MCV_M(2, 2) - (double)MCV_M(1, 2) * MCV_M(2, 0)) +
               MCV_M(0, 2) * ((double)MCV_M(1, 0) * MCV_M(2, 1) - (double)MCV_M(1, 1) * MCV_M(2, 0));
#undef MCV_M
    std::vector<T> a(m, m + (size_t)n * n);
    double result = LUSolve(a.data(), (size_t)n, n, (T*)0, 0, 0);
    if (result)
        for (int i = 0; i < n; i++)
            result *= a[(size_t)i * n + i];
    return result;
}

// 方阵求逆（LU 法）：n <= 3 用闭式，其余用部分主元 LU；奇异时输出清零并返回 false
template <typename T>
bool InvertLU(const T* src, int n, T* dst)
{
#define MCV_S(y, x) src[(size_t)(y) * n + (x)]
#define MCV_D(y, x) dst[(size_t)(y) * n + (x)]
    bool result = false;
    if (n == 1)
    {
        double d = MCV_S(0, 0);
        if (d != 0.)
        {
            result = true;
            MCV_D(0, 0) = (T)(1. / d);
        }
    }
    else if (n == 2)
    {
        double d = (double)MCV_S(0, 0) * MCV_S(1, 1) - (double)MCV_S(0, 1) * MCV_S(1, 0);
        if (d != 0.)
        {
            result = true;
            d = 1. / d;
            const double t0 = MCV_S(0, 0) * d;
            const double t1 = MCV_S(1, 1) * d;
            const double t2 = -MCV_S(0, 1) * d;
            const double t3 = -MCV_S(1, 0) * d;
            MCV_D(1, 1) = (T)t0;
            MCV_D(0, 0) = (T)t1;
            MCV_D(0, 1) = (T)t2;
            MCV_D(1, 0) = (T)t3;
        }
    }
    else if (n == 3)
    {
        double d = Determinant<T>(src, 3);
        if (d != 0.)
        {
            double t[9];
            result = true;
            d = 1. / d;
            t[0] = (((double)MCV_S(1, 1) * MCV_S(2, 2) - (double)MCV_S(1, 2) * MCV_S(2, 1)) * d);
            t[1] = (((double)MCV_S(0, 2) * MCV_S(2, 1) - (double)MCV_S(0, 1) * MCV_S(2, 2)) * d);
            t[2] = (((double)MCV_S(0, 1) * MCV_S(1, 2) - (double)MCV_S(0, 2) * MCV_S(1, 1)) * d);

            t[3] = (((double)MCV_S(1, 2) * MCV_S(2, 0) - (double)MCV_S(1, 0) * MCV_S(2, 2)) * d);
            t[4] = (((double)MCV_S(0, 0) * MCV_S(2, 2) - (double)MCV_S(0, 2) * MCV_S(2, 0)) * d);
            t[5] = (((double)MCV_S(0, 2) * MCV_S(1, 0) - (double)MCV_S(0, 0) * MCV_S(1, 2)) * d);

            t[6] = (((double)MCV_S(1, 0) * MCV_S(2, 1) - (double)MCV_S(1, 1) * MCV_S(2, 0)) * d);
            t[7] = (((double)MCV_S(0, 1) * MCV_S(2, 0) - (double)MCV_S(0, 0) * MCV_S(2, 1)) * d);
            t[8] = (((double)MCV_S(0, 0) * MCV_S(1, 1) - (double)MCV_S(0, 1) * MCV_S(1, 0)) * d);

            for (int k = 0; k < 9; ++k)
                dst[k] = (T)t[k];
        }
    }
    else
    {
        std::vector<T> a(src, src + (size_t)n * n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
                MCV_D(i, j) = (T)(i == j ? 1 : 0);
        result = LUSolve(a.data(), (size_t)n, n, dst, (size_t)n, n) != 0;
    }
#undef MCV_S
#undef MCV_D
    if (!result)
        for (size_t k = 0; k < (size_t)n * n; ++k)
            dst[k] = 0;
    return result;
}

// 最小二乘/线性方程组 A x = b 的 SVD 解（A 为 m x n、m >= n，b 为 m x nb，x 为 n x nb，行主序）。
// 流程与 OpenCV 的 solve(DECOMP_SVD) 相同：对 A 的转置做 Jacobi SVD 后回代，奇异值低于阈值的分量被舍弃
template <typename T>
void SolveSVD(const T* A, int m, int n, const T* b, int nb, T* x)
{
    std::vector<T> at((size_t)n * m), w((size_t)n), vv((size_t)n * n);
    for (int i = 0; i < m; ++i)
        for (int j = 0; j < n; ++j)
            at[(size_t)j * m + i] = A[(size_t)i * n + j];
    JacobiSVD(at.data(), (size_t)m, w.data(), vv.data(), (size_t)n, m, n, n);
    SvdBackSubst<T>(m, n, w.data(), 1, at.data(), m, true, vv.data(), n, true, b, nb, nb, x, nb, (T)(DBL_EPSILON * 2));
}

// 伪逆 dst = V * inv(W) * U^T（SVD 法求逆，A 为 m x n，dst 为 n x m）；返回条件数的倒数（与 OpenCV 的 invert 返回值一致）
template <typename T>
double InvertSVD(const T* A, int m, int n, T* dst)
{
    if (m <= 0 || n <= 0) return 0.;
    std::vector<T> w, u, vt;
    Svd<T>(A, m, n, 0, w, u, vt);
    const int nm = std::min(m, n);
    SvdBackSubst<T>(m, n, w.data(), 1, u.data(), nm, false, vt.data(), n, true, (const T*)0, 0, 0, dst, m, (T)(DBL_EPSILON * 2));
    return w[0] > 0 ? (double)w[nm - 1] / (double)w[0] : 0;
}

// dst = A^T * A（A 为 rows x cols，dst 为 cols x cols，double 累加）
inline void MulTransposedAtA(const double* A, int rows, int cols, double* dst)
{
    for (int i = 0; i < cols; ++i)
        for (int j = i; j < cols; ++j)
        {
            double s = 0;
            for (int k = 0; k < rows; ++k)
                s += A[(size_t)k * cols + i] * A[(size_t)k * cols + j];
            dst[(size_t)i * cols + j] = s;
        }
    for (int i = 0; i < cols; ++i)
        for (int j = 0; j < i; ++j)
            dst[(size_t)i * cols + j] = dst[(size_t)j * cols + i];
}

}
}

#endif
