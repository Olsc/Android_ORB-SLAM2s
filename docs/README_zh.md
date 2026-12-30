![Banner](img/banner_1.svg)
![Banner](img/banner_2.png)

<div align="center">

[简体中文](README_zh.md) · [English](../README.md) · [Русский](README_ru.md) · [한국어](README_ko.md) · [日本語](README_ja.md)

</div>

---

<div align="center">

# 🌿 薄荷AR

**面向移动设备的通用增强现实方案**

</div>

---

<p align="center">
<img alt="Java" src="https://img.shields.io/badge/Java-ED8B00?style=flat-square&logo=openjdk&logoColor=white"/>
<img alt="C++11" src="https://img.shields.io/badge/C++-00599C?style=flat-square&logo=cplusplus&logoColor=white"/>
<img alt="Android" src="https://img.shields.io/badge/Android-3DDC84?style=flat-square&logo=android&logoColor=white"/>
<img alt="NDK" src="https://img.shields.io/badge/NDK-0C1E33?style=flat-square&logo=android&logoColor=white"/>
<img alt="App License: Apache-2.0" src="https://img.shields.io/badge/App_License-Apache--2.0-green?style=flat-square"/>
<img alt="Engine License: GPL-3.0" src="https://img.shields.io/badge/Engine_License-GPL--3.0-blue?style=flat-square"/>
</p>

---

![Banner](img/note1.svg)

## 📋 项目概述

**薄荷 AR（ORB-SLAM2s）** 是面向手机等移动设备打造的通用增强现实（AR）方案。它以视觉检测与定位为核心，理论上可在任意搭载摄像头的 Android 设备上运行。主要能力包括空间扫描、平面检测和基于已保存地图的重定位。

**环境适应：** 

就像汽车换挡一样，针对于不同的情况，本项目也会自动切换处理措施。当相机画面受限时，薄荷 AR 可使用设备传感器作为定位备选。不同手机的传感器品牌和精度各异，缺少针对性适配时难以获得理想的 **6DoF**（六自由度）跟踪效果。点云跟踪丢失时，系统会自动切换到更稳定的 **3DoF**（三自由度）模式。

**设计目标：** 

薄荷 AR 优先提升增强现实的视觉表现、稳定性与响应速度，建图、回环检测等传统 SLAM 能力在本方案中的作用有所弱化。


项目支持在 Windows、Linux 和 macOS 上运行，并兼容多种 CPU 指令集。核心算法参考 ORB-SLAM2，引擎沿用其 GPLv3 开源许可证。详见下方具体说明。

---

## ✨ 核心特性

- **🗺️ 空间扫描** —— 使用单目相机实时构建稀疏点云
- **💾 地图持久化** —— 支持将地图保存到本地存储并重新加载以供将来会话使用
- **🎯 重定位与匹配** —— 加载现有地图时的姿态估计和特征匹配
- **📊 地图统计与管理** —— 实时关键帧 / 地图点数量统计，地图列表管理（含平面标记与 AR 信息元数据）
- **📐 平面检测** —— 基于当前姿态和点云数据的智能地板/表面检测
- **🎨 原生 AR 渲染** —— 使用 **cgltf** 和 OpenGL ES 渲染内置 GLB 模型，并将其放置在检测到的平面上
- **🖱️ AR 对象管理** —— 支持 3D 物体的放置、双指缩放等交互操作，维护多地图锚点生命周期
- **📑 多地图支持** —— 支持多个地图文件的同时加载和匹配

---

## 🎬 优秀社区案例

**AR 手机桌宠（VRM 模型）** · [在小红书观看视频](https://xhslink.com/o/3alHeebbdmw)

<a href="https://xhslink.com/o/3alHeebbdmw">
  <img src="https://sns-na-i1.xhscdn.com/1040g2sg327sd82bo766g5o0gr8fg8utejmsoclg?imageView2/2/w/1080/format/jpg" alt="AR 手机桌宠视频封面" width="280">
</a>

---

## 📱 已测试的 Android 设备

下表测试数据可供参考：

| SoC                     | 设备                    | 记录的 FPS         |
| ----------------------- | --------------------- | --------------- |
| 高通 骁龙 8 Elite           | 小米 15                 | 30 FPS          |
| 高通 骁龙 8 Gen 3           | 红米 K80                | 30 FPS          |
| 高通 骁龙 8 Gen 2           | 小米 13 Pro             | 30 FPS          |
| 高通 骁龙 8+ Gen 1          | 红米 K60                | 30 FPS          |
| 高通 骁龙 870               | 小米 10S                | 30 FPS          |
| 高通 骁龙 7s Gen 2          | Redmi Pad Pro         | 30 FPS          |
| 高通 骁龙 6s Gen 2          | Redmi Pad 2 SE 4G     | 30 FPS          |
| 高通 骁龙 765G 5G           | vivo iQOO Z1x         | 30 FPS          |
| 高通 骁龙 845               | Google Pixel 3        | 30 FPS          |
| 高通 骁龙 835               | 小米 6                  | 30 FPS          |
| 高通 骁龙 AR1 Gen 1         | Rokid Glass3 企业版      | 30 FPS          |
| 联发科 天玑 6300             | 联想小新平板11              | 30 FPS          |
| 紫光展锐 W527               | 超戴 CD12MAX (手表)       | 10 FPS (锁帧)     |

---

## 🗺️ 未来路线图

- [ ] 提高映射速度和初始化
- [ ] 增强 AR 稳定性和 6DoF 鲁棒性
- [ ] 优化渲染管道以获得更高的帧率
- [ ] 加深传感器融合（VIO —— 视觉惯性测程）
- [ ] SLAM 频率降采样和自适应噪声处理
- [ ] 精细的传感器门控逻辑
- [ ] 暗色 / 低质量帧检测与自动跳过
- [ ] 与 **Unity3D** 集成

---

## 📦 拉取源码

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 致谢

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
- [原始 Android 移植项目](https://github.com/Martin20150405/SLAM_AR_Android.git)

---

# 📜 许可证

## ORB-SLAM2 核心库

ORB-SLAM2 核心库以 [GPLv3 许可证](https://github.com/raulmur/ORB_SLAM2/blob/master/LICENSE.txt)发布。有关所有代码/库依赖项（及相关许可证）的列表，请参见 [Dependencies.md](https://github.com/raulmur/ORB_SLAM2/blob/master/Dependencies.md)。

如需商业用途的闭源版本 ORB-SLAM2，请联系作者：orbslam (at) unizar (dot) es。

## 本项目 (ORB-SLAM2s)

- **`app/` 模块**：采用 **[Apache License 2.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/app/LICENSE)** (Apache-2.0). 负责界面交互、相机预览和 GLB 渲染。
- **IPC 接口**（`app/src/main/java/com/orb/slam2s/ipc/` 与 `ISlamService.aidl`）：采用 **Apache-2.0 或 GPLv3 双许可**（任选其一，见 [LICENSE-DUAL.txt](../app/src/main/java/com/orb/slam2s/ipc/LICENSE-DUAL.txt)）。仅包含 AIDL 协议与共享内存客户端。
- **`MenthaAR/` 引擎模块**：基于 ORB-SLAM2 衍生，采用 **[GNU General Public License v3.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/MenthaAR/LICENSE)** (GPLv3) 授权。包含 C++ SLAM 核心算法、姿态传感器与位姿融合。
- **进程隔离**：`app` 与 `MenthaAR` 引擎运行在独立进程中（服务版则位于不同 APK），仅通过 Binder IPC 与共享内存（Ashmem/memfd）传递数据。

### 三种安装包

| 包                         | 模块                  | applicationId    | 许可证              | 说明                          |
| ------------------------- | ------------------- | ---------------- | ---------------- | --------------------------- |
| **app**（完整版）              | `:app`              | `com.orb.slam2s` | 含引擎，按 GPLv3 条款分发 | 包含全部内容，无需安装其他 APK 即可使用      |
| **MenthaAR-Service**（服务包） | `:MenthaAR-Service` | `com.mentha.ar`  | GPLv3            | 独立服务，无桌面启动入口。绑定需要签名级权限。     |
| **app 服务版**（app-lite）     | `:app-lite`         | `com.orb.slam2s` | Apache-2.0       | 搭配 MenthaAR-Service 使用的客户端。 |

完整版与服务版 `applicationId` 相同，不能同时安装。构建命令：`./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`。

### 安装服务版

1. 先安装 `MenthaAR-Service` 服务包，再安装 app 服务版（两者须使用同一签名）。
2. 部分带有厂商自启动管理的手机可能拦截从未运行过的服务包。此时 app 会弹出提示并跳转到对应的设置页，请为 **MenthaAR-Service** 开启自启动，然后返回 app。

### 分发 App

分发 `app` 或 `MenthaAR-Service` 时，须按 GPLv3 提供 `MenthaAR` 引擎的对应源码（或提供源码的书面要约），附上 GPLv3 许可证全文，并标注修改。保留 `app/` 中 Apache-2.0 文件的版权和 NOTICE 信息，且不得对引擎附加限制。

> 本节为摘要，不构成法律意见。商业分发前请咨询律师。

详情请参见 [LICENSE](../LICENSE)、[app/LICENSE](../app/LICENSE) 与 [MenthaAR/LICENSE](../MenthaAR/LICENSE) 文件。

项目合作或其他领域合作咨询，请联系：**OlscStudio@outlook.com**

## 第三方依赖库及开源许可声明

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 许可证**。引擎已不再链接 OpenCV；`mcv/` 中的部分算法（Jacobi SVD、双线性缩放、FAST 结构、PnP RANSAC 流程）参照其 Apache-2.0 实现。
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause 许可证**。用于快速、可扩展的图像匹配。
- **[g2o](https://github.com/RainerKuemmerle/g2o)** —— **BSD 许可证**（其核心部分）。用于图优化及非线性误差最小化。
- **[Eigen3](http://eigen.tuxfamily.org/)** —— **MPL2 (Mozilla Public License v2.0) 许可证**。用于矩阵及线性代数运算。
- **[cgltf](https://github.com/jkuhlmann/cgltf)** —— **MIT 许可证**。单头文件 C 语言 glTF 2.0 / GLB 解析器，用于 app 模块中原生高效加载 3D 模型。

### mcv

矩阵、特征点、图像缩放/扩边/灰度转换、FAST-9、SVD/特征值分解、EPnP + RANSAC、Rodrigues 等全部由 `MenthaAR/src/main/cpp/mcv/` 实现（纯 C++11，无平台指令集依赖），Android、Linux、Windows、macOS 与 PS Vita 共用同一份源码。

### 📝 学术引用

**[单目]** Raúl Mur-Artal, J. M. M. Montiel and Juan D. Tardós. **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. _IEEE Transactions on Robotics,_ vol. 31, no. 5, pp. 1147–1163, 2015. (**2015 IEEE Transactions on Robotics 最佳论文奖**). **[PDF](http://webdiis.unizar.es/~raulmur/MurMontielTardosTRO15.pdf)**

**[立体和 RGB-D]** Raúl Mur-Artal and Juan D. Tardós. **ORB-SLAM2: an Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras**. _IEEE Transactions on Robotics,_ vol. 33, no. 5, pp. 1255–1262, 2017. **[PDF](https://128.84.21.199/pdf/1610.06475.pdf)**

**[DBoW2 地点识别器]** Dorian Gálvez-López and Juan D. Tardós. **Bags of Binary Words for Fast Place Recognition in Image Sequences**. _IEEE Transactions on Robotics,_ vol. 28, no. 5, pp. 1188–1197, 2012. **[PDF](http://doriangalvez.com/php/dl.php?dlp=GalvezTRO12.pdf)**

<details>
<summary>BibTeX 引用</summary>

如果您在学术工作中使用 ORB-SLAM2（单目），请引用：

```bibtex
@article{murTRO2015,
  title={{ORB-SLAM}: a Versatile and Accurate Monocular {SLAM} System},
  author={Mur-Artal, Ra\'ul, Montiel, J. M. M. and Tard\'os, Juan D.},
  journal={IEEE Transactions on Robotics},
  volume={31},
  number={5},
  pages={1147--1163},
  doi = {10.1109/TRO.2015.2463671},
  year={2015}
}
```

如果您在学术工作中使用 ORB-SLAM2（立体或 RGB-D），请引用：

```bibtex
@article{murORB2,
  title={{ORB-SLAM2}: an Open-Source {SLAM} System for Monocular,
          Stereo and {RGB-D} Cameras},
  author={Mur-Artal, Ra\'ul and Tard\'os, Juan D.},
  journal={IEEE Transactions on Robotics},
  volume={33},
  number={5},
  pages={1255--1262},
  doi = {10.1109/TRO.2017.2705103},
  year={2017}
}
```

</details>

如果您在学术工作中使用此 Android 适配版（ORB-SLAM2s），请适当引用本开源地址 URL。

---

# 💻 跨平台支持 (Desktop & Embedded)

除 Android 端外，本项目在 `MenthaAR/src/main/cpp/Thirdparty_Platforms/` 提供了桌面与掌机平台的独立 SLAM 演示与基准测试实现，共用同一套核心 SLAM 算法：

| 平台                 | 目录                                                                          | 说明                                                                                         |
| :------------------- | :---------------------------------------------------------------------------- | :------------------------------------------------------------------------------------------- |
| **Windows**          | [`windows/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/windows/Readme.md) | 支持 MSVC/MinGW，启用 AVX2 指令集加速，支持摄像头实时 SLAM 与离线视频评测                    |
| **Ubuntu / Linux**   | [`ubuntu/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/ubuntu/Readme.md)   | 支持 x86_64、aarch64 以及国产龙芯 **LoongArch64** 架构                                       |
| **macOS**            | [`mac/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/mac/Readme.md)         | 原生适配 Apple Silicon (arm64, NEON) 与 Intel (x86_64, AVX2)，集成 AVFoundation 与 Cocoa GUI |
| **PlayStation Vita** | [`psvita/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/psvita/Readme.md)   | 基于 VitaSDK 的掌机实验版单目 SLAM，支持前后置摄像头实时跟踪、点云绘制与二进制地图存取       |

---

# 🐳吉祥物

<div align="center">

![Mascot](img/mascot-q.png)

_角色：薄荷_

![Banner](img/note2.svg)

_示例效果：《薄荷岛奇遇》_

</div>

---

<br>

# ♥ 贡献者

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)