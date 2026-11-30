![Banner](docs/img/banner_1.png)
![Banner](docs/img/banner_2.png)

<div align="center">

[简体中文](docs/README_zh.md) · [English](README.md) · [Русский](docs/README_ru.md) · [한국어](docs/README_ko.md) · [日本語](docs/README_ja.md)

</div>

---

<div align="center">

# 🌿 MenthaAR

**Visual SLAM solution compatible with almost all Android phones**

</div>

---

> **In a nutshell**: An enhanced spatial computing tool based on ORB-SLAM2 for Android, providing stable 6DoF spatial positioning for mobile devices.

<p align="center">
<img alt="Java" src="https://img.shields.io/badge/Java-ED8B00?style=flat-square&logo=openjdk&logoColor=white"/>
<img alt="C++11" src="https://img.shields.io/badge/C++-00599C?style=flat-square&logo=cplusplus&logoColor=white"/>
<img alt="Android" src="https://img.shields.io/badge/Android-3DDC84?style=flat-square&logo=android&logoColor=white"/>
<img alt="NDK" src="https://img.shields.io/badge/NDK-0C1E33?style=flat-square&logo=android&logoColor=white"/>
<img alt="App License: Apache-2.0" src="https://img.shields.io/badge/App_License-Apache--2.0-green?style=flat-square"/>
<img alt="Engine License: GPL-3.0" src="https://img.shields.io/badge/Engine_License-GPL--3.0-blue?style=flat-square"/>
</p>

---

## 🙏 Acknowledgments

**【Solemn Thanks】 Original ORB-SLAM2 Core：**

https://github.com/raulmur/ORB_SLAM2

**【Solemn Thanks】 Original Android ORB-SLAM2 Project：**

https://github.com/Martin20150405/SLAM_AR_Android.git

---

# 🎯 ORB-SLAM2s: Android Spatial Computing & Lightweight AR Demo

_The lowercase 's' in ORB-SLAM2s stands for **Smart · Swift · Small**, emphasizing enhanced intelligence, faster performance, and lighter weight compared to the original ORB-SLAM2._

This project uses lowercase 's'. Another paper with uppercase 'S' named ORB-SLAM2S:

```
(Y. Diao, R. Cen, F. Xue and X. Su, "ORB-SLAM2S: A Fast ORB-SLAM2 System
with Sparse Optical Flow Tracking," 2021 13th International Conference
on Advanced Computational Intelligence (ICACI), Wanzhou, China, 2021,
pp. 160-165, doi: 10.1109/ICACI52617.2021.9435915.)
```

It shares similar performance optimization concepts with this project, though its methods have not yet been integrated. This paper can serve as a valuable reference for future optimization directions. Sincere gratitude to the scholars for their contributions and sharing.

---

## 📋 Project Overview

**ORB-SLAM2s** is an enhanced spatial computing tool based on ORB-SLAM2 for Android. It supports real-time sparse point cloud mapping, map saving/loading, and relocation matching. By combining computer vision, inertial navigation (IMU), and Augmented Reality (AR) technologies, this project provides stable **6DoF** (Six Degrees of Freedom) spatial positioning for mobile devices.

### 🤔 Why ORB-SLAM2 instead of ORB-SLAM3?

- **Lightweight Design**: Fewer dependencies and streamlined code, making it easier to compile and deploy on mobile platforms.
- **About IMU & VIO Support**:
  - **High Barrier of ORB-SLAM3**: The VIO in the official implementation is **tightly coupled**, requiring high-quality IMU and strict **Camera-IMU timestamp synchronization**. This is common in robotics but difficult to achieve "out of the box" on Android phones via standard APIs.
  - **Android Reality**: Most existing Android devices use asynchronous acquisition for Camera and IMU, lacking a unified hardware synchronization framework, and consumer-grade IMUs have significant noise/drift. Without strict calibration and synchronization, VIO is more prone to divergence than pure visual SLAM. The SENSOR_TIMESTAMP method is only available in Android 11 and later.
- **Low Resource Consumption**: Lower CPU and RAM requirements compared to ORB-SLAM3.
- **Practical Efficiency**: Performance in monocular-only scenarios is comparable to ORB-SLAM3 for standard mobile use cases.

---

## ✨ Core Features

- **🗺️ Point Cloud SLAM Mapping** —— Real-time sparse mapping based on monocular camera input
- **💾 Map Persistence** —— Save maps to local storage and reload them for future sessions
- **🎯 Relocalization & Matching** —— Pose estimation and feature matching upon loading existing maps
- **📊 Confidence Visualization** —— Visual tracking of keypoints and matching statistics between current frames and the loaded map
- **📐 Plane Detection** —— Intelligent floor/surface detection based on current pose and point cloud data
- **🎨 Native AR Rendering** —— High-performance 3D rendering via **cgltf** and OpenGL ES, supporting fast loading of large GLB/glTF 3D models and interactive placement on detected planes
- **🌑 Dark Frame Detection** —— Automatically skips dark or low-quality frames to prevent SLAM thread blocking
- **🖱️ AR Object Management** —— Place, scale (pinch gesture), and interact with 3D objects, with persistent multi-map anchor lifecycle management
- **🧭 3DOF Orientation Tracking** —— Three-degrees-of-freedom orientation tracking using onboard device sensors, with multi-tier fallback (Rotation Vector / Game Rotation Vector / Accelerometer + Magnetometer / Gyroscope integration / Gravity only), providing smooth attitude compensation during visual tracking loss or quick panning
- **📑 Multi-Map Support** —— Simultaneous loading and matching of multiple map files
- **🖥️ Cross-Platform Support** —— Standalone desktop and embedded platform implementations for Windows, macOS, Linux (including LoongArch64), PlayStation Vita, and more, featuring offline benchmarking tools

---

## ⚡ Performance Metrics

Currently tested primarily on Qualcomm Snapdragon platform CPUs:

| SoC                      | Device                   | Performance      |
| ------------------------ | ------------------------ | ---------------- |
| Snapdragon 8 Elite       | Xiaomi 15                | 30 FPS           |
| Snapdragon 8 Gen 3       | Redmi K80                | 30 FPS           |
| Snapdragon 8 Gen 2       | Xiaomi 13 Pro            | 30 FPS           |
| Snapdragon 8+ Gen 1      | Redmi K60                | 30 FPS           |
| Snapdragon 870           | Xiaomi 10S               | 30 FPS           |
| Snapdragon 7s Gen 2      | Redmi Pad Pro            | 30 FPS           |
| Snapdragon 6s Gen 2      | Redmi Pad 2 SE 4G        | 30 FPS           |
| Snapdragon 765G 5G       | vivo iQOO Z1x            | 30 FPS           |
| Snapdragon 835           | Xiaomi 6                 | 30 FPS           |
| Snapdragon AR1 Gen 1     | Rokid Glass3 ENTERPRISE  | 30 FPS           |
| MediaTek Dimensity 6300  | Lenovo Xiaoxin Pad 11    | 30 FPS           |
| UNISOC W527              | Chaodai CD12MAX (Watch)  | 10 FPS (Locked)  |

### 🌑 Dark Frame Detection

To ensure a smooth user experience, the system monitors exposure levels. When the environment is too dark, SLAM tracking is paused to avoid computational lag and "lost" states.

---

## ✅ Progress Tracker

- [x] Sparse Point Cloud SLAM Mapping
- [x] Map Save / Load functionality
- [x] Relocalization Matching
- [x] Native AR Rendering Engine
- [x] Dark Frame Skip Logic
- [x] 3D AR Object Management & Multi-map Anchor Persistence
- [x] Simultaneous loading and matching of multiple map files
- [x] 3DoF Sensor fusion & auxiliary tracking
- [x] Cross-platform standalone support (Windows / macOS / Linux / LoongArch64 / PS Vita, etc.)

## 🗺️ Future Roadmap

- [ ] Improve mapping speed and initialization
- [ ] Enhance AR stability and 6DoF robustness
- [ ] Optimize rendering pipeline for higher frame rates
- [ ] Deepen sensor fusion (VIO —— Visual Inertial Odometry)
- [ ] SLAM frequency downsampling and adaptive noise handling
- [ ] Refined sensor gating logic
- [ ] Integration with **Unity3D**

---

## 📦 Pull Source Code

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 Acknowledgments

This project is built upon the following excellent open-source libraries:

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
- [DBoW2](https://github.com/dorian3d/DBoW2)
- [g2o](https://github.com/RainerKuemmerle/g2o)
- [Eigen](http://eigen.tuxfamily.org/)

---

# 📚 ORB-SLAM2

**Authors:** [Raul Mur-Artal](http://webdiis.unizar.es/~raulmur/), [Juan D. Tardos](http://webdiis.unizar.es/~jdtardos/), [J. M. M. Montiel](http://webdiis.unizar.es/~josemari/) and [Dorian Galvez-Lopez](http://doriangalvez.com/) ([DBoW2](https://github.com/dorian3d/DBoW2))

ORB-SLAM2 is a real-time SLAM library for **Monocular**, **Stereo** and **RGB-D** cameras that computes the camera trajectory and a sparse 3D reconstruction (in the stereo and RGB-D case with true scale). It is able to detect loops and relocalize the camera in real time. We provide examples to run the SLAM system in the [KITTI dataset](http://www.cvlibs.net/datasets/kitti/eval_odometry.php) as stereo or monocular, in the [TUM dataset](http://vision.in.tum.de/data/datasets/rgbd-dataset) as RGB-D or monocular, and in the [EuRoC dataset](http://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) as stereo or monocular.

<a href="https://www.youtube.com/embed/ufvPS5wJAx0" target="_blank"><img src="http://img.youtube.com/vi/ufvPS5wJAx0/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>
<a href="https://www.youtube.com/embed/T-9PYCKhDLM" target="_blank"><img src="http://img.youtube.com/vi/T-9PYCKhDLM/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>
<a href="https://www.youtube.com/embed/kPwy8yA4CKM" target="_blank"><img src="http://img.youtube.com/vi/kPwy8yA4CKM/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>

### 📖 Related Publications

**[Monocular]** Raúl Mur-Artal, J. M. M. Montiel and Juan D. Tardós. **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. _IEEE Transactions on Robotics,_ vol. 31, no. 5, pp. 1147–1163, 2015. (**2015 IEEE Transactions on Robotics Best Paper Award**). **[PDF](http://webdiis.unizar.es/~raulmur/MurMontielTardosTRO15.pdf)**

**[Stereo and RGB-D]** Raúl Mur-Artal and Juan D. Tardós. **ORB-SLAM2: an Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras**. _IEEE Transactions on Robotics,_ vol. 33, no. 5, pp. 1255–1262, 2017. **[PDF](https://128.84.21.199/pdf/1610.06475.pdf)**

**[DBoW2 Place Recognizer]** Dorian Gálvez-López and Juan D. Tardós. **Bags of Binary Words for Fast Place Recognition in Image Sequences**. _IEEE Transactions on Robotics,_ vol. 28, no. 5, pp. 1188–1197, 2012. **[PDF](http://doriangalvez.com/php/dl.php?dlp=GalvezTRO12.pdf)**

---

# 📜 License

## ORB-SLAM2 Core Library

The ORB-SLAM2 core library is released under a [GPLv3 license](https://github.com/raulmur/ORB_SLAM2/blob/master/LICENSE.txt). For a list of all code/library dependencies (and associated licenses), please see [Dependencies.md](https://github.com/raulmur/ORB_SLAM2/blob/master/Dependencies.md).

For a closed-source version of ORB-SLAM2 for commercial purposes, please contact the authors: orbslam (at) unizar (dot) es.

## This Project (ORB-SLAM2s)

This project adopts a modular license architecture based on Android IPC process isolation:

- **`app/` Module**: Licensed under the **[Apache License, Version 2.0](app/LICENSE)** (Apache-2.0). Contains UI, camera preview and GLB rendering only. Its source code contains no GPL-only code: the service edition (`app-lite`) has no dependency on the engine at all, and the full edition links the engine as a separate module.
- **IPC interface** (`app/src/main/java/com/orb/slam2s/ipc/` and `ISlamService.aidl`): **dual-licensed under Apache-2.0 or GPLv3** (either one, see [LICENSE-DUAL.txt](app/src/main/java/com/orb/slam2s/ipc/LICENSE-DUAL.txt)). It contains only the AIDL protocol and the shared-memory client.
- **`MenthaAR/` Engine Module**: Derived from ORB-SLAM2 and released under the **[GNU General Public License v3.0](MenthaAR/LICENSE)** (GPLv3). Contains the C++ SLAM algorithms, pose sensors and pose fusion.
- **Process Isolation**: `app` and the `MenthaAR` engine run in separate processes (in the service edition, in separate APKs) and exchange data only through Binder IPC and SharedMemory (Ashmem/memfd).

### Three Packages

| Package | Module | applicationId | License | Description |
|---|---|---|---|---|
| **app** (full) | `:app` | `com.orb.slam2s` | GPLv3 terms (bundles the engine) | Everything in one APK, no other APK needed |
| **MenthaAR** (service) | `:MenthaAR-Service` | `com.mentha.ar` | GPLv3 | Service-only APK with no launcher entry (its icon only appears in the system settings app list); binding is protected by a signature-level permission |
| **app-lite** (service edition) | `:app-lite` | `com.orb.slam2s` | Apache-2.0 | App only, no engine code; requires the MenthaAR service APK, so the app part stays fully separated and can use a different license. Must be signed with the same key as the service APK |

The full and service editions share the same `applicationId`, so they cannot be installed side by side. Build with `./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`.

### Installing the Service Edition

1. Install the `MenthaAR` service APK, then the app-lite APK (both must be signed with the same key).
2. On phones with a vendor auto-start manager, the system may block a service that has never been launched. The app then shows a prompt and opens the matching settings page: allow auto-start for **MenthaAR** (the entry with the same icon as the app) and return to the app.

### Distributing the App

The full `app` APK built from this repository includes the GPLv3 engine (`MenthaAR`) as a runtime dependency. If you distribute that APK, you must comply with GPLv3 for the engine: provide the corresponding source code of `MenthaAR` (or a written offer to provide it), include the GPLv3 license text, and mark any modifications you make. The Apache-2.0 files in `app/` keep their own copyright and NOTICE requirements. The Apache-2.0 license of `app/` must not add restrictions on the GPLv3 engine. For the service edition, `app-lite` (Apache-2.0) contains no engine code; the `MenthaAR` service APK is GPLv3-only, and distributing it carries the same GPLv3 obligations (provide the `MenthaAR` source code, include the license text, mark modifications).

This is a summary, not legal advice. Consult a lawyer before commercial distribution.

See [LICENSE](LICENSE), [app/LICENSE](app/LICENSE), and [MenthaAR/LICENSE](MenthaAR/LICENSE) for details.

For project collaboration or other field cooperation inquiries, please contact: **OlscStudio@outlook.com**

## Third-Party Dependencies and Licenses

This project relies on several excellent open-source third-party libraries. We strictly adhere to their respective open-source licenses:

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 License**. The engine no longer links OpenCV; some algorithms in `mcv/` (Jacobi SVD, bilinear resize, FAST structure, PnP RANSAC flow) follow its Apache-2.0 implementation.
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause License**. Used for fast and scalable image matching.
- **[DBoW2](https://github.com/dorian3d/DBoW2)** —— **BSD License**. Used for basic vocabulary vectors and feature matching structures.
- **[g2o](https://github.com/RainerKuemmerle/g2o)** —— **BSD License** (core components). Used for non-linear optimization.
- **[Eigen3](http://eigen.tuxfamily.org/)** —— **MPL2 (Mozilla Public License v2.0)**. Used for matrix operations and algebraic calculations.
- **[cgltf](https://github.com/jkuhlmann/cgltf)** —— **MIT License**. Single-file C glTF 2.0 / GLB parser used for native, high-performance 3D model loading in the app module.

For any issues related to third-party licenses, please refer to their respective official repositories.

### 📝 Academic Citations

If you use ORB-SLAM2 (Monocular) in an academic work, please cite:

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

If you use ORB-SLAM2 (Stereo or RGB-D) in an academic work, please cite:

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

If you use this Android adaptation (ORB-SLAM2s) in an academic work, please acknowledge this work appropriately.

---

# ⚙️ Prerequisites

## mcv (in-house vision library)

The SLAM engine no longer depends on OpenCV. Matrices, key points, image resize/border/gray conversion, FAST-9, SVD / eigen decomposition, EPnP + RANSAC and Rodrigues are implemented in `MenthaAR/src/main/cpp/mcv/` (plain C++11, no CPU-specific intrinsics), shared by Android, Linux, Windows, macOS and PS Vita builds. OpenCV is only used by the desktop demo programs for video capture and GUI.

## HBST (Hierarchical Bag of Scalable Trees)

We have integrated [srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst) for fast and scalable image matching. It significantly improves loop closing and relocalization performance compared to DBoW2.

## Eigen3

Required by g2o (see below). Download and install instructions can be found at: http://eigen.tuxfamily.org

## DBoW2 and g2o (Included in Thirdparty folder)

We use modified versions of the [DBoW2](https://github.com/dorian3d/DBoW2) library to perform place recognition and [g2o](https://github.com/RainerKuemmerle/g2o) library to perform non-linear optimizations. Both modified libraries (which are BSD) are included in the _Thirdparty_ folder.

---

# 💻 Cross-Platform Support (Desktop & Embedded)

Beyond Android, this project provides standalone SLAM implementations and offline benchmark tools for desktop and handheld platforms under `MenthaAR/src/main/cpp/Thirdparty_Platforms/`, sharing the identical core SLAM algorithm:

| Platform             | Directory                                                                  | Description                                                                                                                          |
| :------------------- | :------------------------------------------------------------------------- | :----------------------------------------------------------------------------------------------------------------------------------- |
| **Windows**          | [`windows/`](MenthaAR/src/main/cpp/Thirdparty_Platforms/windows/Readme.md) | Supports MSVC/MinGW, AVX2 SIMD acceleration, live camera SLAM, and offline video benchmarks                                          |
| **Ubuntu / Linux**   | [`ubuntu/`](MenthaAR/src/main/cpp/Thirdparty_Platforms/ubuntu/Readme.md)   | Supports x86_64, aarch64, and Chinese domestic **LoongArch64** architectures                                                         |
| **macOS**            | [`mac/`](MenthaAR/src/main/cpp/Thirdparty_Platforms/mac/Readme.md)         | Native support for Apple Silicon (arm64, NEON) and Intel (x86_64, AVX2), with AVFoundation and Cocoa GUI                             |
| **PlayStation Vita** | [`psvita/`](MenthaAR/src/main/cpp/Thirdparty_Platforms/psvita/Readme.md)   | Experimental homebrew monocular SLAM using VitaSDK, supporting front/rear cameras, point cloud rendering, and binary map persistence |

---

# 🧭 About Inertial Navigation (IMU) & Sensor Fusion

Reference Research: https://github.com/Olsc/Android_3dof

Based on the research above, this project has integrated onboard sensor 3DoF orientation tracking and sensor-assisted pose estimation:
- **Multi-Tier Sensor Fallback Strategy**: Prioritizes `TYPE_ROTATION_VECTOR`, automatically falls back to `TYPE_GAME_ROTATION_VECTOR` when a magnetometer is absent, and utilizes accelerometer + magnetometer or gyroscope numerical integration with complementary filtering as secondary fallbacks. On devices without a gyroscope, the final tier derives pitch and roll from the gravity vector alone, ensuring compatibility across all Android devices.
- **SLAM Motion Compensation**: When visual tracking degrades or momentarily loses lock during rapid camera movements or occlusion, sensor orientation changes provide pose dead reckoning and continuity smoothing, stabilizing the AR experience.
- **Future Direction**: Tightly-coupled Visual-Inertial Odometry (VIO) with hardware timestamp synchronization remains under ongoing development.

---

# 🧮 Theoretical Computational Complexity

![benchmark](docs/workload_benchmark_tools/benchmark_workload.svg)

---

# 🐳 Mascot

<div align="center">

![Mascot](docs/img/mascot-q.png)

_Character: Mentha_

</div>

---

<br>

# ♥ Contributors

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)
