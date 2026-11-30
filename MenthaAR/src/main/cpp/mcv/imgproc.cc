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

#include "mcv/imgproc.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace mcv
{

namespace
{

const int kCoefBits = 11;
const int kCoefScale = 1 << kCoefBits;
const size_t kMaxTables = 16;

inline int FloorF(float v)
{
    const int i = (int)v;
    return i - (i > v);
}

inline int16_t SatShort(float v)
{
    long r = std::lrintf(v);
    if (r > 32767)
        r = 32767;
    else if (r < -32768)
        r = -32768;
    return (int16_t)r;
}

// REFLECT_101 的下标折叠：-1 -> 1，len -> len-2，可多次反射
inline int Reflect101(int p, int len)
{
    if (len == 1)
        return 0;
    while ((unsigned)p >= (unsigned)len)
    {
        if (p < 0)
            p = -p;
        else
            p = 2 * (len - 1) - p;
    }
    return p;
}

}

const Resizer::Table& Resizer::GetTable(int srcW, int srcH, int dstW, int dstH)
{
    for (size_t i = 0; i < mTables.size(); ++i)
    {
        const Table& t = mTables[i];
        if (t.srcW == srcW && t.srcH == srcH && t.dstW == dstW && t.dstH == dstH)
            return t;
    }
    if (mTables.size() >= kMaxTables)
        mTables.erase(mTables.begin());
    mTables.push_back(Table());
    Table& t = mTables.back();
    t.srcW = srcW;
    t.srcH = srcH;
    t.dstW = dstW;
    t.dstH = dstH;
    t.lofs.resize((size_t)dstW);
    t.alpha0.resize((size_t)dstW);
    t.alpha1.resize((size_t)dstW);
    t.yofs.resize((size_t)dstH);
    t.beta.resize((size_t)dstH * 2);

    const double invScaleX = (double)dstW / srcW;
    const double invScaleY = (double)dstH / srcH;
    const double scaleX = 1. / invScaleX;
    const double scaleY = 1. / invScaleY;

    t.xmax = dstW;
    for (int dx = 0; dx < dstW; ++dx)
    {
        float fx = (float)((dx + 0.5) * scaleX - 0.5);
        int sx = FloorF(fx);
        fx -= sx;
        if (sx < 0)
        {
            fx = 0;
            sx = 0;
        }
        int16_t a0 = SatShort((1.f - fx) * kCoefScale);
        int16_t a1 = SatShort(fx * kCoefScale);
        if (sx + 1 >= srcW)
        {
            // 右侧越界：只取最后一列，权重为 1；之后的列都如此
            t.xmax = std::min(t.xmax, dx);
            sx = srcW - 1;
            a0 = (int16_t)kCoefScale;
            a1 = 0;
        }
        t.lofs[dx] = sx;
        t.alpha0[dx] = a0;
        t.alpha1[dx] = a1;
    }

    for (int dy = 0; dy < dstH; ++dy)
    {
        float fy = (float)((dy + 0.5) * scaleY - 0.5);
        const int sy = FloorF(fy);
        fy -= sy;
        t.yofs[dy] = sy;
        t.beta[(size_t)dy * 2] = SatShort((1.f - fy) * kCoefScale);
        t.beta[(size_t)dy * 2 + 1] = SatShort(fy * kCoefScale);
    }
    return t;
}

void Resizer::Linear8u(const uint8_t* src, size_t srcStep, int srcW, int srcH,
                       uint8_t* dst, size_t dstStep, int dstW, int dstH)
{
    if (srcW <= 0 || srcH <= 0 || dstW <= 0 || dstH <= 0)
        return;

    if (srcW == dstW && srcH == dstH)
    {
        for (int y = 0; y < dstH; ++y)
            std::memcpy(dst + (size_t)y * dstStep, src + (size_t)y * srcStep, (size_t)dstW);
        return;
    }

    // 整数倍 2 缩小：权重恒为 1/2，逐位等于 2x2 均值
    if (srcW == dstW * 2 && srcH == dstH * 2)
    {
        for (int y = 0; y < dstH; ++y)
        {
            const uint8_t* r0 = src + (size_t)(2 * y) * srcStep;
            const uint8_t* r1 = r0 + srcStep;
            uint8_t* d = dst + (size_t)y * dstStep;
            for (int x = 0; x < dstW; ++x)
                d[x] = (uint8_t)((r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1] + 2) >> 2);
        }
        return;
    }

    const Table& t = GetTable(srcW, srcH, dstW, dstH);
    mRows.resize((size_t)dstW * 2);
    mPairs.resize((size_t)dstW * 2);
    int16_t* slotH[2] = {mRows.data(), mRows.data() + dstW};
    int rowIdx[2] = {-1, -1};

    const int* __restrict lofs = t.lofs.data();
    const int16_t* __restrict al0 = t.alpha0.data();
    const int16_t* __restrict al1 = t.alpha1.data();
    const int xmax = t.xmax;
    uint8_t* __restrict LR = mPairs.data();

    for (int dy = 0; dy < dstH; ++dy)
    {
        const int sy0 = t.yofs[dy];
        const int need[2] = {std::min(std::max(sy0, 0), srcH - 1), std::min(std::max(sy0 + 1, 0), srcH - 1)};

        // 取得两个源行的横向插值结果：已缓存的直接复用，缺的写入不被占用的槽
        int use[2] = {-1, -1};
        for (int k = 0; k < 2; ++k)
            for (int s = 0; s < 2; ++s)
                if (rowIdx[s] == need[k])
                    use[k] = s;
        for (int k = 0; k < 2; ++k)
        {
            if (use[k] >= 0)
                continue;
            const int slot = (rowIdx[0] == need[0] || rowIdx[0] == need[1]) ? 1 : 0;
            const uint8_t* S = src + (size_t)need[k] * srcStep;
            int16_t* __restrict H = slotH[slot];
            int dx = 0;
            for (; dx < xmax; ++dx)
                std::memcpy(LR + 2 * dx, S + lofs[dx], 2);
            for (; dx < dstW; ++dx)
            {
                LR[2 * dx] = S[lofs[dx]];
                LR[2 * dx + 1] = S[lofs[dx]];
            }
            for (int x = 0; x < dstW; ++x)
                H[x] = (int16_t)((LR[2 * x] * (int)al0[x] + LR[2 * x + 1] * (int)al1[x]) >> 4);
            rowIdx[slot] = need[k];
            use[k] = slot;
            if (k == 0 && need[1] == need[0])
                use[1] = slot;
        }

        const int b0 = t.beta[(size_t)dy * 2], b1 = t.beta[(size_t)dy * 2 + 1];
        const int16_t* __restrict S0 = slotH[use[0]];
        const int16_t* __restrict S1 = slotH[use[1]];
        uint8_t* __restrict d = dst + (size_t)dy * dstStep;
        for (int x = 0; x < dstW; ++x)
            d[x] = (uint8_t)((((b0 * (int)S0[x]) >> 16) + ((b1 * (int)S1[x]) >> 16) + 2) >> 2);
    }
}

void CopyMakeBorderReflect101(const uint8_t* src, size_t srcStep, int srcW, int srcH,
                              uint8_t* dst, size_t dstStep, int top, int bottom, int left, int right)
{
    const int outH = srcH + top + bottom;
    for (int y = 0; y < outH; ++y)
    {
        const uint8_t* s = src + (size_t)Reflect101(y - top, srcH) * srcStep;
        uint8_t* d = dst + (size_t)y * dstStep;
        if (d + left != s)
            std::memcpy(d + left, s, (size_t)srcW);
        for (int x = 0; x < left; ++x)
            d[x] = s[Reflect101(x - left, srcW)];
        for (int x = 0; x < right; ++x)
            d[left + srcW + x] = s[Reflect101(srcW + x, srcW)];
    }
}

void ToGray8u(const uint8_t* src, size_t srcStep, int w, int h, int channels, bool blueFirst,
              uint8_t* dst, size_t dstStep)
{
    const int c0 = blueFirst ? 3735 : 9798;
    const int c2 = blueFirst ? 9798 : 3735;
    const int c1 = 19235;
    for (int y = 0; y < h; ++y)
    {
        const uint8_t* s = src + (size_t)y * srcStep;
        uint8_t* d = dst + (size_t)y * dstStep;
        for (int x = 0; x < w; ++x, s += channels)
            d[x] = (uint8_t)((s[0] * c0 + s[1] * c1 + s[2] * c2 + (1 << 14)) >> 15);
    }
}

}
