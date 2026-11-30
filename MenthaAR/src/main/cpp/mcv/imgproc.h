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

#ifndef MCV_IMGPROC_H
#define MCV_IMGPROC_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mcv
{

// 8 位单通道双线性缩放。像素中心对齐，横向 11 位定点权重，纵向先右移 4 位再按 11 位权重加权，
// 末尾 (x + 2) >> 2 取整；按整数倍 2 缩小时等价于 2x2 均值 (a+b+c+d+2)>>2。
// 同一对象缓存最近若干种尺寸组合的坐标表，可在金字塔各层之间反复使用；不可跨线程并发使用。
class Resizer
{
public:
    void Linear8u(const uint8_t* src, size_t srcStep, int srcW, int srcH,
                  uint8_t* dst, size_t dstStep, int dstW, int dstH);

private:
    struct Table
    {
        int srcW = 0, srcH = 0, dstW = 0, dstH = 0;
        int xmax = 0;                // 前 xmax 列有左右两个源列，其后只取最后一个源列
        std::vector<int> lofs;       // 每个目标列的左源列
        std::vector<int16_t> alpha0; // 左权重
        std::vector<int16_t> alpha1; // 右权重
        std::vector<int> yofs;       // 每个目标行的上源行（可越界，取行时夹取）
        std::vector<int16_t> beta;   // 每个目标行的上下权重（2 个）
    };

    const Table& GetTable(int srcW, int srcH, int dstW, int dstH);

    std::vector<Table> mTables;
    std::vector<int16_t> mRows;  // 两个源行的横向插值结果（已右移 4 位）缓存
    std::vector<uint8_t> mPairs; // 单个源行聚集出的相邻像素对（左在前）
};

// 复制并按 REFLECT_101（边缘不重复的镜像）扩边：dst 为 (srcH+top+bottom) x (srcW+left+right)，8 位单通道
void CopyMakeBorderReflect101(const uint8_t* src, size_t srcStep, int srcW, int srcH,
                              uint8_t* dst, size_t dstStep, int top, int bottom, int left, int right);

// 8 位 RGB/BGR/RGBA/BGRA 转灰度：(R*9798 + G*19235 + B*3735 + 16384) >> 15，channels 为 3 或 4，blueFirst 表示 B 在最前
void ToGray8u(const uint8_t* src, size_t srcStep, int w, int h, int channels, bool blueFirst,
              uint8_t* dst, size_t dstStep);

}

#endif
