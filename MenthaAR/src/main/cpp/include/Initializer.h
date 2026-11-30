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

#ifndef INITIALIZER_H
#define INITIALIZER_H

#include "mcv/mcv.h"
#include "Frame.h"
#include "Config.h"

using namespace std;

namespace ORB_SLAM2
{

// 单目 SLAM 初始化器，双目与 RGB-D 模式不使用
class Initializer
{
    typedef pair<int,int> Match;

public:

    // 固定参考帧
    Initializer(const Frame &ReferenceFrame, float sigma = INITIALIZER_SIGMA, int iterations = INITIALIZER_RANSAC_ITERS);

    // 并行计算基础矩阵和单应矩阵
    // 选择模型并尝试恢复运动和运动结构
    bool Initialize(const Frame &CurrentFrame, const vector<int> &vMatches12,
                    mcv::Mat &R21, mcv::Mat &t21, vector<mcv::Point3f> &vP3D, vector<bool> &vbTriangulated);

private:

    void FindHomography(vector<bool> &vbMatchesInliers, float &score, mcv::Mat &H21);
    void FindFundamental(vector<bool> &vbInliers, float &score, mcv::Mat &F21);

    mcv::Mat ComputeH21(const vector<mcv::Point2f> &vP1, const vector<mcv::Point2f> &vP2);
    mcv::Mat ComputeF21(const vector<mcv::Point2f> &vP1, const vector<mcv::Point2f> &vP2);

    // nInliers 顺带返回内点数
    float CheckHomography(const mcv::Mat &H21, const mcv::Mat &H12, vector<bool> &vbMatchesInliers, float sigma, int &nInliers);

    float CheckFundamental(const mcv::Mat &F21, vector<bool> &vbMatchesInliers, float sigma, int &nInliers);

    bool ReconstructF(vector<bool> &vbMatchesInliers, mcv::Mat &F21, mcv::Mat &K,
                      mcv::Mat &R21, mcv::Mat &t21, vector<mcv::Point3f> &vP3D, vector<bool> &vbTriangulated, float minParallax, int minTriangulated);

    bool ReconstructH(vector<bool> &vbMatchesInliers, mcv::Mat &H21, mcv::Mat &K,
                      mcv::Mat &R21, mcv::Mat &t21, vector<mcv::Point3f> &vP3D, vector<bool> &vbTriangulated, float minParallax, int minTriangulated);

    void Triangulate(const mcv::KeyPoint &kp1, const mcv::KeyPoint &kp2, const mcv::Mat &P1, const mcv::Mat &P2, mcv::Mat &x3D);

    void Normalize(const vector<mcv::KeyPoint> &vKeys, vector<mcv::Point2f> &vNormalizedPoints, mcv::Mat &T);

    int CheckRT(const mcv::Mat &R, const mcv::Mat &t, const vector<mcv::KeyPoint> &vKeys1, const vector<mcv::KeyPoint> &vKeys2,
                       const vector<Match> &vMatches12, vector<bool> &vbInliers,
                       const mcv::Mat &K, vector<mcv::Point3f> &vP3D, float th2, vector<bool> &vbGood, float &parallax);

    void DecomposeE(const mcv::Mat &E, mcv::Mat &R1, mcv::Mat &R2, mcv::Mat &t);

    // 参考帧中的关键点(帧1)
    vector<mcv::KeyPoint> mvKeys1;

    // 当前帧中的关键点(帧2)
    vector<mcv::KeyPoint> mvKeys2;

    // 从参考帧到当前帧的匹配
    vector<Match> mvMatches12;
    vector<bool> mvbMatched1;

    // 标定参数
    mcv::Mat mK;

    // 标准差和方差
    float mSigma, mSigma2;

    // Ransac最大迭代次数
    int mMaxIterations;

    // Ransac集合
    vector<vector<size_t> > mvSets;

    // 两帧关键点的归一化坐标与变换（Initialize 中计算一次，H/F 两个线程只读共享）
    vector<mcv::Point2f> mvPn1, mvPn2;
    mcv::Mat mT1, mT2;
};

} // namespace ORB_SLAM2

#endif // INITIALIZER_H