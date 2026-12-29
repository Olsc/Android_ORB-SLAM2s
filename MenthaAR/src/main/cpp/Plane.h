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

/**
 * Created by Ads on 2017/1/15.
 * 由Olsc于2025/8/25开始进行修改
 */

#ifndef ORB_SLAM2_AR_PLANE_H
#define ORB_SLAM2_AR_PLANE_H

#include "Common.h"
#include "mcv/mcv.h"
#include "include/System.h"

// 平面类：表示 3D 空间中的平面，包含法向量、原点与坐标变换
class Plane
{
public:
    // 从地图点集合构造平面，用 PCA（协方差矩阵最小特征向量）拟合
    Plane(const std::vector<ORB_SLAM2::MapPoint*> &vMPs, const mcv::Mat &Tcw);

    // 带重力先验的构造：upWorld 为 SLAM 世界系下指向天空的单位向量(3x1 float)，
    // 法向取其反向，点云只用于确定平面位置，不再由 PCA 决定倾角
    Plane(const std::vector<ORB_SLAM2::MapPoint*> &vMPs, const mcv::Mat &Tcw, const mcv::Mat &upWorld);

    // 从法向量和原点构造平面
    Plane(const float &nx, const float &ny, const float &nz,
          const float &ox, const float &oy, const float &oz,
          const float &rang = 0.0f);

    // SO(3) 李代数指数映射：旋转向量转旋转矩阵（Rodrigues 公式）
    mcv::Mat AlignUp(float nx, float ny, float nz);
    mcv::Mat ExpSO3(const float &x, const float &y, const float &z);

    // SO(3)李代数指数映射的向量版本
    mcv::Mat ExpSO3(const mcv::Mat &v);

    // 根据地图点重新计算平面参数，用 PCA 更新法向量和原点
    void Recompute();

    // 法向与重力(正或反方向)夹角不超过 maxAngleDeg 时，把法向吸附到重力方向并重算；返回是否吸附。
    // outAngleDeg 返回吸附前法向与竖直轴的夹角(0~90)，用于日志诊断
    bool SnapToGravity(const mcv::Mat &upWorld, float maxAngleDeg, float *outAngleDeg = nullptr);

    // 平面法向量（3x1矩阵）
    mcv::Mat n;

    // 平面原点（3x1矩阵）
    mcv::Mat o;

    // 平面绕法向量的旋转角度(物体水平朝向)；首次计算时取"正面朝向相机"，后续保持不变
    float rang;

    // 水平朝向是否已确定(从文件加载的平面已带有保存的 rang)
    bool mYawInitialized = false;

    // 从世界坐标系到平面坐标系的变换矩阵（4x4）
    mcv::Mat Tpw;

    // OpenGL格式的平面变换矩阵（列主序，16个float）
    float glTpw[16]{};

    // 定义平面的地图点集合
    std::vector<ORB_SLAM2::MapPoint*> mvMPs;

    // 首次观测平面时的相机位姿（用于确定法向量方向）
    mcv::Mat mTcw;

    // 从相机中心指向平面原点的向量
    mcv::Mat XC;

    // 重力先验：世界系下指向天空的单位向量，空表示纯视觉拟合
    mcv::Mat gUp;

    // 诊断：点云 PCA 法向与重力竖直轴的夹角(0~90 度)，仅在使用重力先验时有效，否则为 -1
    float pcaGravityAngleDeg = -1.0f;
};

#endif // ORB_SLAM2_AR_PLANE_H