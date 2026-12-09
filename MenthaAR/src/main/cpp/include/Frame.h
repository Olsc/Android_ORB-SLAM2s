/**
* This file is part of ORB-SLAM2.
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

#ifndef FRAME_H
#define FRAME_H

#include<vector>

#include "MapPoint.h"
#include "HBSTTypes.h"
#include "KeyFrame.h"
#include "ORBextractor.h"
#include "Config.h"

#include "mcv/mcv.h"

namespace ORB_SLAM2
{
//#define FRAME_GRID_ROWS 48
//#define FRAME_GRID_COLS 64

class MapPoint;
class KeyFrame;

class Frame
{
public:
    Frame();

    // 复制构造函数
    Frame(const Frame &frame);

    // 显式声明拷贝构造会抑制隐式移动
    Frame(Frame &&frame) = default;
    Frame& operator=(Frame &&frame) = default;
    Frame& operator=(const Frame &frame) = default;

    // 由灰度图像构造单目帧
    Frame(const mcv::Mat &imGray, const double &timeStamp, ORBextractor* extractor, mcv::Mat &K, mcv::Mat &distCoef, const float &bf, const float &thDepth = 0.0f);

    // 在图像上提取ORB。0表示左图像，1表示右图像。
    void ExtractORB(int flag, const mcv::Mat &im);

    // 设置相机位姿。
    void SetPose(mcv::Mat Tcw);

    // 从相机位姿计算旋转、平移和相机中心矩阵。
    void UpdatePoseMatrices();

    // 返回相机中心。
    inline mcv::Mat GetCameraCenter(){
        return mOw.clone();
    }

    // 读取相机中心到栈上
    inline void GetCameraCenter(mcv::Point3f& out) const {
        out.x = mOw.at<float>(0);
        out.y = mOw.at<float>(1);
        out.z = mOw.at<float>(2);
    }

    // 返回旋转的逆
    inline mcv::Mat GetRotationInverse(){
        return mRwc.clone();
    }

    // 读取旋转逆矩阵（行优先 3x3）
    inline void GetRotationInverse(float out[9]) const {
        out[0]=mRwc.at<float>(0,0); out[1]=mRwc.at<float>(0,1); out[2]=mRwc.at<float>(0,2);
        out[3]=mRwc.at<float>(1,0); out[4]=mRwc.at<float>(1,1); out[5]=mRwc.at<float>(1,2);
        out[6]=mRwc.at<float>(2,0); out[7]=mRwc.at<float>(2,1); out[8]=mRwc.at<float>(2,2);
    }

    // 检查地图点是否在相机的视锥体内
    // 并填充地图点的变量以供跟踪使用
    bool isInFrustum(MapPoint* pMP, float viewingCosLimit);

    // 计算关键点的单元格（如果在网格外则返回false）
    bool PosInGrid(const mcv::KeyPoint &kp, int &posX, int &posY);

    std::vector<size_t> GetFeaturesInArea(const float &x, const float  &y, const float  &r, const int minLevel=-1, const int maxLevel=-1) const;

    // 结果写入调用方缓冲区，语义与返回值版一致
    void GetFeaturesInArea(const float &x, const float &y, const float &r,
                           std::vector<size_t> &vIndices,
                           const int minLevel=-1, const int maxLevel=-1) const;

public:

    // 特征提取器。
    ORBextractor* mpORBextractorLeft = nullptr;

    // 帧时间戳。
    double mTimeStamp = 0.0;

    // 相机内参矩阵与畸变系数。
    mcv::Mat mK;
    static float fx;
    static float fy;
    static float cx;
    static float cy;
    static float invfx;
    static float invfy;
    mcv::Mat mDistCoef;

    // 立体基线乘以fx。
    float mbf = 0.0f;

    // 立体基线（米）。
    float mb = 0.0f;

    // 关键点数量。
    int N = 0;

    // 关键点向量：原始（仅可视化）与去畸变（系统实际使用）。
    std::vector<mcv::KeyPoint> mvKeys;
    std::vector<mcv::KeyPoint> mvKeysUn;

    // ORB描述符，每行与一个关键点关联。
    mcv::Mat mDescriptors;

    // HBST树缓存，用于快速匹配
    std::shared_ptr<HBSTTree> mpTree;
    std::shared_ptr<HBSTTree> GetHBSTTree();

    // 与关键点关联的地图点，未关联时为空指针。
    std::vector<MapPoint*> mvpMapPoints;

    // 标识异常值关联的标志。
    std::vector<bool> mvbOutlier;

    // 关键点被分配到网格中的单元格以减少投影地图点时的匹配复杂度。
    static float mfGridElementWidthInv;
    static float mfGridElementHeightInv;
    // CSR 网格：单元格 c = ix*FRAME_GRID_ROWS+iy 的索引区间为 [mGridStart[c], mGridStart[c+1])
    std::vector<int> mGridStart;
    std::vector<std::size_t> mGridIdx;

    // 相机位姿。
    mcv::Mat mTcw;

    // 当前和下一帧id。
    static long unsigned int nNextId;
    long unsigned int mnId = 0;

    // 参考关键帧。
    KeyFrame* mpReferenceKF = nullptr;

    // 尺度金字塔信息。
    int mnScaleLevels = 0;
    float mfScaleFactor = 1.0f;
    float mfLogScaleFactor = 0.0f;
    std::vector<float> mvScaleFactors;
    std::vector<float> mvInvScaleFactors;
    std::vector<float> mvLevelSigma2;
    std::vector<float> mvInvLevelSigma2;

    // 去畸变后的图像边界。
    static float mnMinX;
    static float mnMaxX;
    static float mnMinY;
    static float mnMaxY;

    static bool mbInitialComputations;

private:

    // 计算去畸变后的图像边界（在构造函数中调用）。
    void ComputeImageBounds(const mcv::Mat &imLeft);

    // 将关键点分配给网格以加速特征匹配（在构造函数中调用）。
    void AssignFeaturesToGrid();

    // 旋转、平移和相机中心
    mcv::Mat mRcw;
    mcv::Mat mtcw;
    mcv::Mat mRwc;
    mcv::Mat mOw; // 相机光心在世界系下的坐标

    // 连续紧凑平坦浮点数组缓存
    float mRcw_arr[9]{};
    float mtcw_arr[3]{};
    float mOw_arr[3]{};
};

}// namespace ORB_SLAM2

#endif // FRAME_H