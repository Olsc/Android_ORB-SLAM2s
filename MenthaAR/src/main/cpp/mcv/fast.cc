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
 *
 * FAST 角点检测的分段测试定义来自 E. Rosten 与 T. Drummond（BSD 3-Clause，Copyright (c) 2006, 2008 Edward Rosten）；
 * 逐行候选、完整判定、评分与三行滑窗非极大抑制的流程参照 OpenCV 的 FAST 实现
 * （Apache-2.0，Copyright (C) 2000-2022, Intel Corporation, Willow Garage Inc., Itseez Inc. and OpenCV Foundation）。
 * 检测结果（位置、顺序、响应）与二者逐位一致，由 docs/algorithm_audit/bench/fast_cmp.cpp 在真实图像上验证。
 */

#include "mcv/fast.h"

#include <algorithm>
#include <cstring>

namespace mcv
{

namespace
{

// 圆周 16 点相对中心的偏移 (dx, dy)，自下方正中心起顺时针
const int kRing[16][2] = {
    {0, 3}, {1, 3}, {2, 2}, {3, 1}, {3, 0}, {3, -1}, {2, -2}, {1, -3},
    {0, -3}, {-1, -3}, {-2, -2}, {-3, -1}, {-3, 0}, {-3, 1}, {-2, 2}, {-1, 3}};

// 圆周上是否存在连续 9 点同亮于 v+t 或同暗于 v-t（环绕展开为 25 点）
inline bool IsCorner(const uint8_t* ptr, const int* pixel, int t)
{
    const int v = ptr[0];
    const int hi = v + t;
    const int lo = v - t;
    int c0 = 0;
    int c1 = 0;
    for (int k = 0; k < 25; ++k)
    {
        const int x = ptr[pixel[k]];
        if (x > hi)
        {
            if (++c0 > 8)
                return true;
            c1 = 0;
        }
        else if (x < lo)
        {
            if (++c1 > 8)
                return true;
            c0 = 0;
        }
        else
        {
            c0 = 0;
            c1 = 0;
        }
    }
    return false;
}

// 响应：使该点仍满足分段测试的最大阈值。差值 d[k] = v - 圆周点，取所有 9 连弧的最小差（亮/暗两侧）的最大值再减 1
inline int CornerScore(const uint8_t* ptr, const int* pixel, int threshold)
{
    const int v = ptr[0];
    int d[25];
    for (int k = 0; k < 25; ++k)
        d[k] = v - ptr[pixel[k]];

    int a0 = threshold;
    for (int k = 0; k < 16; k += 2)
    {
        int a = std::min(d[k + 1], d[k + 2]);
        a = std::min(a, d[k + 3]);
        if (a <= a0)
            continue;
        a = std::min(a, d[k + 4]);
        a = std::min(a, d[k + 5]);
        a = std::min(a, d[k + 6]);
        a = std::min(a, d[k + 7]);
        a = std::min(a, d[k + 8]);
        a0 = std::max(a0, std::min(a, d[k]));
        a0 = std::max(a0, std::min(a, d[k + 9]));
    }

    int b0 = -a0;
    for (int k = 0; k < 16; k += 2)
    {
        int b = std::max(d[k + 1], d[k + 2]);
        b = std::max(b, d[k + 3]);
        b = std::max(b, d[k + 4]);
        b = std::max(b, d[k + 5]);
        if (b >= b0)
            continue;
        b = std::max(b, d[k + 6]);
        b = std::max(b, d[k + 7]);
        b = std::max(b, d[k + 8]);
        b0 = std::min(b0, std::max(b, d[k]));
        b0 = std::min(b0, std::max(b, d[k + 9]));
    }
    return -b0 - 1;
}

}

#if defined(__clang__) || defined(__GNUC__)
#define MCV_FAST_VECTOR 1
typedef uint8_t V16u8 __attribute__((vector_size(16)));
typedef int8_t V16s8 __attribute__((vector_size(16)));

inline V16u8 Load16(const uint8_t* p)
{
    V16u8 v;
    std::memcpy(&v, p, 16);
    return v;
}

inline V16u8 Splat16(uint8_t x)
{
    V16u8 v = {x, x, x, x, x, x, x, x, x, x, x, x, x, x, x, x};
    return v;
}

// 比较结果为 0xFF/0x00 的字节掩码
inline V16u8 Gt(V16u8 a, V16u8 b) { return (V16u8)(a > b); }
inline V16u8 Lt(V16u8 a, V16u8 b) { return (V16u8)(a < b); }
inline V16u8 Max8(V16u8 a, V16u8 b) { return Gt(a, b) & a | ~Gt(a, b) & b; }

inline bool AnySet(V16u8 m)
{
    uint64_t w[2];
    std::memcpy(w, &m, 16);
    return (w[0] | w[1]) != 0;
}

// 16 个连续像素的完整判定：返回每个字节 0xFF 表示该像素是角点
inline V16u8 BlockCorners(const uint8_t* ptr, const int* pixel, V16u8 hi, V16u8 lo)
{
    V16u8 c0 = Splat16(0), c1 = Splat16(0), m0 = Splat16(0), m1 = Splat16(0);
    for (int k = 0; k < 25; ++k)
    {
        const V16u8 x = Load16(ptr + pixel[k]);
        const V16u8 mb = Gt(x, hi);
        const V16u8 md = Lt(x, lo);
        c0 = (c0 - mb) & mb;
        c1 = (c1 - md) & md;
        m0 = Max8(m0, c0);
        m1 = Max8(m1, c1);
    }
    return Gt(Max8(m0, m1), Splat16(8));
}
#endif

void Fast9::Detect(const uint8_t* img, size_t step, int cols, int rows, int threshold, bool nms, std::vector<FastHit>& out)
{
    out.clear();
    if (cols < 7 || rows < 7)
        return;

    const int t = std::min(std::max(threshold, 0), 255);
    const uint8_t t8 = (uint8_t)t;
    const uint8_t c255 = (uint8_t)(255 - t);

    int pixel[25];
    for (int k = 0; k < 16; ++k)
        pixel[k] = kRing[k][0] + kRing[k][1] * (int)step;
    for (int k = 16; k < 25; ++k)
        pixel[k] = pixel[k - 16];

    mScore.assign((size_t)cols * 3, 0);
    mCand.assign((size_t)cols + 16, 0);
    mPos.assign((size_t)(cols + 1) * 3, 0);
    uint8_t* const cand = mCand.data();
    const int jend = cols - 3;
    const size_t s3 = step * 3;

    for (int i = 3; i < rows - 2; ++i)
    {
        uint8_t* curr = mScore.data() + (size_t)((i - 3) % 3) * cols;
        int* cornerpos = mPos.data() + (size_t)((i - 3) % 3) * (cols + 1) + 1;
        std::memset(curr, 0, (size_t)cols);
        int ncorners = 0;

        if (i < rows - 3)
        {
            const uint8_t* r = img + (size_t)i * step;
            const uint8_t* n = r + s3;
            const uint8_t* s = r - s3;

            int j = 3;
#ifdef MCV_FAST_VECTOR
            {
                const V16u8 tv = Splat16(t8), c255v = Splat16(c255);
                for (; j + 16 <= jend; j += 16)
                {
                    const uint8_t* ptr = r + j;
                    const V16u8 v = Load16(ptr);
                    const V16u8 hi = (Gt(v, c255v) & c255v | ~Gt(v, c255v) & v) + tv;
                    const V16u8 lo = (Gt(v, tv) & v | ~Gt(v, tv) & tv) - tv;
                    const V16u8 x0 = Load16(n + j), x1 = Load16(ptr + 3), x2 = Load16(s + j), x3 = Load16(ptr - 3);
                    const V16u8 b0 = Gt(x0, hi), b1 = Gt(x1, hi), b2 = Gt(x2, hi), b3 = Gt(x3, hi);
                    const V16u8 d0 = Lt(x0, lo), d1 = Lt(x1, lo), d2 = Lt(x2, lo), d3 = Lt(x3, lo);
                    V16u8 m = (b0 & b1) | (b1 & b2) | (b2 & b3) | (b3 & b0) | (d0 & d1) | (d1 & d2) | (d2 & d3) | (d3 & d0);
                    if (!AnySet(m))
                        continue;
                    m = BlockCorners(ptr, pixel, hi, lo);
                    if (!AnySet(m))
                        continue;
                    uint8_t mb[16];
                    std::memcpy(mb, &m, 16);
                    for (int q = 0; q < 16; ++q)
                    {
                        if (!mb[q])
                            continue;
                        cornerpos[ncorners++] = j + q;
                        if (nms)
                            curr[j + q] = (uint8_t)CornerScore(ptr + q, pixel, t);
                    }
                }
            }
#endif
            // 标量部分：预筛后做完整判定
            for (; j < jend; ++j)
            {
                const uint8_t* ptr = r + j;
                const uint8_t v = ptr[0];
                const uint8_t hi = (uint8_t)((v < c255 ? v : c255) + t8);
                const uint8_t lo = (uint8_t)((v > t8 ? v : t8) - t8);
                const uint8_t x0 = n[j], x1 = ptr[3], x2 = s[j], x3 = ptr[-3];
                const uint8_t b0 = x0 > hi, b1 = x1 > hi, b2 = x2 > hi, b3 = x3 > hi;
                const uint8_t d0 = x0 < lo, d1 = x1 < lo, d2 = x2 < lo, d3 = x3 < lo;
                if (!((b0 & b1) | (b1 & b2) | (b2 & b3) | (b3 & b0) | (d0 & d1) | (d1 & d2) | (d2 & d3) | (d3 & d0)))
                    continue;
                if (!IsCorner(ptr, pixel, t))
                    continue;
                cornerpos[ncorners++] = j;
                if (nms)
                    curr[j] = (uint8_t)CornerScore(ptr, pixel, t);
            }
        }

        cornerpos[-1] = ncorners;
        if (i == 3)
            continue;

        const uint8_t* prev = mScore.data() + (size_t)((i - 4 + 3) % 3) * cols;
        const uint8_t* pprev = mScore.data() + (size_t)((i - 5 + 3) % 3) * cols;
        cornerpos = mPos.data() + (size_t)((i - 4 + 3) % 3) * (cols + 1) + 1;
        ncorners = cornerpos[-1];
        for (int k = 0; k < ncorners; ++k)
        {
            const int j = cornerpos[k];
            const int score = prev[j];
            if (!nms ||
                (score > prev[j + 1] && score > prev[j - 1] &&
                 score > pprev[j - 1] && score > pprev[j] && score > pprev[j + 1] &&
                 score > curr[j - 1] && score > curr[j] && score > curr[j + 1]))
            {
                FastHit h;
                h.x = j;
                h.y = i - 1;
                h.score = score;
                out.push_back(h);
            }
        }
    }
}

}
