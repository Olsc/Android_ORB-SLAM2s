# MenthaAR PS Vita

MenthaAR 的 PlayStation Vita 版本（实验性）。

---

## ✨ 功能

| 功能       | 说明                                                                         |
| ---------- | ---------------------------------------------------------------------------- |
| 单目 SLAM  | 完整 ORB-SLAM2：ORB 特征、地图初始化、跟踪、局部建图、回环（HBST）、g2o 优化 |
| 实时相机   | 后置 / 前置相机，640×360 ABGR，30 FPS                                        |
| 点云显示   | 将 `GetAllMapPoints()` 按 `Tcw` 投影绘制；青色=新建点，绿色=已加载点         |
| 特征点     | `GetTrackedKeyPointsUn()` 跟踪特征点叠加显示                                 |
| 地图持久化 | `SaveMap` / `LoadMap`，二进制地图 `ux0:data/MenthaAR/mentha_map.bin`         |
| HUD        | 跟踪状态、FPS、关键帧数、地图点数、跟踪点数                                  |

---

## 🎮 操作

| 按键       | 功能                                          |
| ---------- | --------------------------------------------- |
| **O**      | 保存地图到 `ux0:data/MenthaAR/mentha_map.bin` |
| **□**      | 从该路径读取地图                              |
| **△**      | 重置 SLAM（清空当前地图）                     |
| **L1**     | 显示 / 隐藏点云                               |
| **R1**     | 在“全部地图点” / “仅已加载地图点”之间切换     |
| **SELECT** | 切换前 / 后相机                               |
| **START**  | 退出（会先安全关闭 SLAM 线程）                |

> 使用方式与桌面版一致：启动后**缓慢平移/旋转相机**让系统完成初始化，HUD 显示
> `TRACKING OK` 后即可到处扫描；移动过快会显示 `TRACKING LOST`。

---

## 🔨 编译

需要 [VitaSDK](https://vitasdk.org/)：

```bash
export VITASDK=/usr/local/vitasdk
export PATH=$VITASDK/bin:$PATH

# 安装图形库 vita2d（VitaSDK 默认不包含，由 vdpm 提供）
vdpm install vita/libvita2d

cd MenthaAR/src/main/cpp/Thirdparty_Platforms/psvita
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

> `vdpm` 随 VitaSDK 一起安装于 `$VITASDK/bin/vdpm`。若提示
> `vita2d.h: No such file or directory`，说明 `vita/libvita2d` 尚未安装，
> 重新执行上面的 `vdpm install` 即可（会自动装好 freetype/zlib/libpng
> 等依赖）。

产物：

| 文件                   | 说明                                        |
| ---------------------- | ------------------------------------------- |
| `MenthaAR_PSVita.vpk`  | 可安装到 Vita / VitaShell / Vita3K 的安装包 |
| `MenthaAR_PSVita.self` | 压缩后的 SELF                               |
| `MenthaAR_PSVita.velf` | 中间 ELF（未压缩，可 `nm` 查看符号）        |

---

## 🧩 引擎如何在 Vita 上编译

引擎不依赖 OpenCV：矩阵、特征点、图像缩放、FAST、SVD/特征值分解、EPnP + RANSAC 等全部由工程自带的
`MenthaAR/src/main/cpp/mcv/` 实现（纯 C++11，无平台指令集依赖），与 Android 版共用同一份源码，
Vita 版只需把 `mcv/*.cc` 加入引擎源码列表即可。因此不再需要 mini OpenCV 预编译库、
`saturate.hpp` 影子头文件和 calib3d 兼容层。

`thirdparty/libopencv4` 子模块已不再被任何构建引用，可按需移除：
`git submodule deinit -f thirdparty/libopencv4 && git rm -f thirdparty/libopencv4`。
