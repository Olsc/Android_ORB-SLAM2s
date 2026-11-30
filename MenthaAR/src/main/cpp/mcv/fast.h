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

#ifndef MCV_FAST_H
#define MCV_FAST_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mcv
{

// FAST 角点：像素坐标与响应（响应 = 该点仍为角点时的最大阈值）
struct FastHit
{
    int x;
    int y;
    int score;
};

// FAST-9/16 角点检测（Rosten & Drummond 的分段测试：圆周 16 点中存在连续 9 点同时亮于 v+t 或暗于 v-t）。
// 检测范围为距图像边缘 3 像素以内的点之外，输出按行优先排列；nms 为真时只保留响应严格大于 8 邻域内其它角点的点。
// 内部缓冲随对象复用，同一对象不可跨线程并发使用。
class Fast9
{
public:
    void Detect(const uint8_t* img, size_t step, int cols, int rows, int threshold, bool nms, std::vector<FastHit>& out);

private:
    std::vector<uint8_t> mScore;   // 3 行响应缓冲
    std::vector<uint8_t> mCand;    // 当前行的预筛掩码
    std::vector<int> mPos;         // 3 行角点列号（首项为个数）
};

}

#endif
