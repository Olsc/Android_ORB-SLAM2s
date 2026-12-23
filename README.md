![Banner](docs/img/banner_1.svg)
![Banner](docs/img/banner_2.png)

<div align="center">

[简体中文](docs/README_zh.md) · [English](README.md) · [Русский](docs/README_ru.md) · [한국어](docs/README_ko.md) · [日本語](docs/README_ja.md)

</div>

---

<div align="center">

# 🌿 MenthaAR

**A general-purpose augmented reality solution for mobile devices**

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

## 🙏 Acknowledgments

**【Solemn Thanks】 Original ORB-SLAM2 Core：**

https://github.com/raulmur/ORB_SLAM2

**【Solemn Thanks】 Original Android ORB-SLAM2 Project：**

https://github.com/Martin20150405/SLAM_AR_Android.git

---

![Banner](docs/img/note1.svg)

## 📋 Project Overview

**MenthaAR (ORB-SLAM2s)** is a general-purpose augmented reality (AR) solution for smartphones and other mobile devices. It relies primarily on visual detection and localization and can, in principle, run on any Android device equipped with a camera. Its main capabilities include spatial scanning, plane detection, and relocalization against saved maps.

**Tracking and fallback.** MenthaAR uses onboard sensors as a fallback when the camera view is limited. Sensor vendors and accuracy vary across phones, so reliable **6DoF** tracking is difficult without device-specific tuning. If point cloud tracking is lost, MenthaAR automatically switches to a more stable **3DoF** mode.

**Design priorities.** MenthaAR prioritizes AR visual quality, stability, and responsiveness. Traditional SLAM functions such as mapping and loop closure have a reduced role.

**Platforms and license.** The project supports Windows, Linux, and macOS across multiple CPU instruction sets. The core algorithms draw on ORB-SLAM2, and the engine retains its GPLv3 license.

---

## ✨ Core Features

- **🗺️ Point Cloud SLAM Mapping** —— Real-time sparse mapping based on monocular camera input
- **💾 Map Persistence** —— Save maps to local storage and reload them for future sessions
- **🎯 Relocalization & Matching** —— Pose estimation and feature matching upon loading existing maps
- **📊 Map Statistics & Management** —— Real-time keyframe / map-point counts and a map list with plane flags and AR-info metadata
- **📐 Plane Detection** —— Intelligent floor/surface detection based on current pose and point cloud data
- **🎨 Native AR Rendering** —— Uses **cgltf** and OpenGL ES to render the bundled GLB model and place it on a detected plane
- **🖱️ AR Object Management** —— Place, scale (pinch gesture), and interact with 3D objects, with persistent multi-map anchor lifecycle management
- **🧭 3DOF Orientation Tracking** —— Three-degrees-of-freedom orientation tracking using onboard device sensors, with multi-tier fallback (Game Rotation Vector / Rotation Vector / Gyroscope integration / Accelerometer + Magnetometer / Gravity only), providing smooth attitude compensation during visual tracking loss or quick panning
- **📑 Multi-Map Support** —— Simultaneous loading and matching of multiple map files
- **🖥️ Cross-Platform Support** —— Standalone desktop and embedded platform implementations for Windows, macOS, Linux (including LoongArch64), PlayStation Vita, and more, featuring offline benchmarking tools

---

## 📱 Tested Android devices

The test results below are provided for reference.

| SoC                      | Device                   | Reported FPS |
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

---

## ✅ Progress Tracker

- [x] Sparse Point Cloud SLAM Mapping
- [x] Map Save / Load functionality
- [x] Relocalization Matching
- [x] Native AR Rendering Engine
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
- [ ] Dark / low-quality frame detection and automatic skip
- [ ] Integration with **Unity3D**

---

## 📦 Pull Source Code

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 Acknowledgments

This project is built upon the following excellent open-source libraries:

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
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
| **MenthaAR-Service** (service) | `:MenthaAR-Service` | `com.mentha.ar` | GPLv3 | Service-only APK with no launcher entry (its icon only appears in the system settings app list); binding is protected by a signature-level permission |
| **app-lite** (service edition) | `:app-lite` | `com.orb.slam2s` | Apache-2.0 | App only, no engine code; requires the MenthaAR service APK, so the app part stays fully separated and can use a different license. Must be signed with the same key as the service APK |

The full and service editions share the same `applicationId`, so they cannot be installed side by side. Build with `./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`.

### Installing the Service Edition

1. Install the `MenthaAR-Service` service APK, then the app-lite APK (both must be signed with the same key).
2. On phones with a vendor auto-start manager, the system may block a service that has never been launched. The app then shows a prompt and opens the matching settings page: allow auto-start for **MenthaAR-Service** and return to the app.

### Distributing the App

The full `app` APK built from this repository includes the GPLv3 engine (`MenthaAR`) as a runtime dependency. If you distribute that APK, you must comply with GPLv3 for the engine: provide the corresponding source code of `MenthaAR` (or a written offer to provide it), include the GPLv3 license text, and mark any modifications you make. The Apache-2.0 files in `app/` keep their own copyright and NOTICE requirements. The Apache-2.0 license of `app/` must not add restrictions on the GPLv3 engine. For the service edition, `app-lite` (Apache-2.0) contains no engine code; the `MenthaAR` service APK is GPLv3-only, and distributing it carries the same GPLv3 obligations (provide the `MenthaAR` source code, include the license text, mark modifications).

This is a summary, not legal advice. Consult a lawyer before commercial distribution.

See [LICENSE](LICENSE), [app/LICENSE](app/LICENSE), and [MenthaAR/LICENSE](MenthaAR/LICENSE) for details.

For project collaboration or other field cooperation inquiries, please contact: **OlscStudio@outlook.com**

## Third-Party Dependencies and Licenses

This project relies on several excellent open-source third-party libraries. We strictly adhere to their respective open-source licenses:

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 License**. The engine no longer links OpenCV; some algorithms in `mcv/` (Jacobi SVD, bilinear resize, FAST structure, PnP RANSAC flow) follow its Apache-2.0 implementation.
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause License**. Used for fast and scalable image matching.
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

# ⚙️ SLAM engine dependencies

## mcv

The SLAM engine no longer depends on OpenCV. Matrices, key points, image resize/border/gray conversion, FAST-9, SVD / eigen decomposition, EPnP + RANSAC and Rodrigues are implemented in `MenthaAR/src/main/cpp/mcv/` (plain C++11, no CPU-specific intrinsics), shared by Android, Linux, Windows, macOS and PS Vita builds.

## HBST (Hierarchical Bag of Scalable Trees)

We use [srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst) for image matching in loop closure and relocalization.

## Eigen3

Required by g2o (see below). Download and install instructions can be found at: http://eigen.tuxfamily.org

## g2o (Included in Thirdparty folder)

We use a modified version of the [g2o](https://github.com/RainerKuemmerle/g2o) library to perform non-linear optimizations. The modified library (which is BSD) is included in the _Thirdparty_ folder.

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

# 🐳 Mascot

<div align="center">

![Mascot](docs/img/mascot-q.png)

_Character: Mentha_

![Banner](docs/img/note2.svg)

_Demo: Adventures on Mint Island_

</div>

---

<br>

# ♥ Contributors

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)