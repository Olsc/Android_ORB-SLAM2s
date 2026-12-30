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
 */

#include "mcv/fast.h"
#if defined(__aarch64__) && defined(__ARM_NEON) && defined(__AARCH64EL__)
#include <arm_neon.h>
#define MCV_FAST_MASK_NEON 1
#endif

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
// Clang 提供逐元素内建函数时优先使用，否则回退到掩码运算
#if defined(__clang__) && defined(__has_builtin)
#if __has_builtin(__builtin_elementwise_min) && __has_builtin(__builtin_elementwise_max) && __has_builtin(__builtin_elementwise_sub_sat)
#define MCV_FAST_ELEMWISE 1
#endif
#endif
#ifdef MCV_FAST_ELEMWISE
inline V16u8 VMin(V16u8 a, V16u8 b) { return __builtin_elementwise_min(a, b); }
inline V16u8 VMax(V16u8 a, V16u8 b) { return __builtin_elementwise_max(a, b); }
inline V16u8 SubSat(V16u8 a, V16u8 b) { return __builtin_elementwise_sub_sat(a, b); }
#else
inline V16u8 VMin(V16u8 a, V16u8 b) { const V16u8 m = Lt(a, b); return (m & a) | (~m & b); }
inline V16u8 VMax(V16u8 a, V16u8 b) { const V16u8 m = Gt(a, b); return (m & a) | (~m & b); }
inline V16u8 SubSat(V16u8 a, V16u8 b) { return (a - b) & Gt(a, b); }
#endif

inline bool AnySet(V16u8 m)
{
    uint64_t w[2];
    std::memcpy(w, &m, 16);
    return (w[0] | w[1]) != 0;
}

// 相邻两个起点的 9 连弧共享中间 8 点。亮侧取两端较亮者，再与
// 中间 8 点求最小值，等价于两个弧最小值的较大者。暗侧交换 min/max。
// 灰度域合并 8 对候选后，只需对最优弧做一次饱和减法。
template <bool Bright>
inline V16u8 BlockSide(const uint8_t* ptr, const int* pixel, V16u8 center)
{
    const auto limit = [](V16u8 a, V16u8 b) { return Bright ? VMin(a, b) : VMax(a, b); };
    const auto best = [](V16u8 a, V16u8 b) { return Bright ? VMax(a, b) : VMin(a, b); };
    V16u8 ring[16], pair[8], quad[8], score[8];
    for (int i = 0; i < 16; ++i)
        ring[i] = Load16(ptr + pixel[i]);
    for (int i = 0; i < 8; ++i)
        pair[i] = limit(ring[2*i+1], ring[(2*i+2) & 15]);
    for (int i = 0; i < 8; ++i)
        quad[i] = limit(pair[i], pair[(i+1) & 7]);
    for (int i = 0; i < 8; ++i) {
        const V16u8 middle = limit(quad[i], quad[(i+2) & 7]);
        const V16u8 edge = best(ring[2*i], ring[(2*i+9) & 15]);
        score[i] = limit(middle, edge);
    }
    const V16u8 a = best(best(score[0], score[1]), best(score[2], score[3]));
    const V16u8 b = best(best(score[4], score[5]), best(score[6], score[7]));
    return Bright ? SubSat(best(a, b), center) : SubSat(center, best(a, b));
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
                    // 紧凑预筛：9 连弧必含相邻的两个上下左右采样点；亮侧与暗侧分别判断，无候选的一侧整体跳过
                    const V16u8 mBright = (b0 & b1) | (b1 & b2) | (b2 & b3) | (b3 & b0);
                    const V16u8 mDark = (d0 & d1) | (d1 & d2) | (d2 & d3) | (d3 & d0);
                    const bool hasBright = AnySet(mBright), hasDark = AnySet(mDark);
                    if (!hasBright && !hasDark)
                        continue;
                    // 同时计算角点掩码与响应；亮暗两侧不会同时越过阈值，只计算有候选的一侧，与两侧取最大值等价
                    V16u8 S;
                    if (hasBright && hasDark)
                        S = VMax(BlockSide<0>(ptr, pixel, v), BlockSide<1>(ptr, pixel, v));
                    else if (hasBright)
                        S = BlockSide<1>(ptr, pixel, v);
                    else
                        S = BlockSide<0>(ptr, pixel, v);
                    const V16u8 m = Gt(S, tv);
                    if (!AnySet(m))
                        continue;
                    const V16u8 sc = (S - Splat16(1)) & m;
                    std::memcpy(curr + j, &sc, 16);
#ifdef MCV_FAST_MASK_NEON
                    // 每个 0xff 字节保留一位，从低到高对应从左到右的列。
                    const uint8x8_t packed = vshrn_n_u16(vreinterpretq_u16_u8(m), 4);
                    uint64_t bits = vget_lane_u64(vreinterpret_u64_u8(packed), 0) & 0x1111111111111111ULL;
                    while (bits) {
                        cornerpos[ncorners++] = j + (__builtin_ctzll(bits) >> 2);
                        bits &= bits - 1;
                    }
#else
                    uint8_t mb[16];
                    std::memcpy(mb, &m, 16);
                    for (int q = 0; q < 16; ++q)
                        if (mb[q])
                            cornerpos[ncorners++] = j + q;
#endif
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