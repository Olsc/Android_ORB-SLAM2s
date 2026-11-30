![Banner](img/banner_1.png)
![Banner](img/banner_2.png)

<div align="center">

[简体中文](README_zh.md) · [English](../README.md) · [Русский](README_ru.md) · [한국어](README_ko.md) · [日本語](README_ja.md)

</div>

---

<div align="center">

# 🌿 박하AR

**거의 모든 안드로이드 폰과 호환되는 비주얼 SLAM 솔루션**

</div>

---

> **한 줄 요약**：ORB-SLAM2를 기반으로 한 Android 고급형 공간 컴퓨팅 도구로, 모바일 기기에 안정적인 6DoF 공간 포지셔닝을 제공합니다.

<p align="center">
<img alt="Java" src="https://img.shields.io/badge/Java-ED8B00?style=flat-square&logo=openjdk&logoColor=white"/>
<img alt="C++11" src="https://img.shields.io/badge/C++-00599C?style=flat-square&logo=cplusplus&logoColor=white"/>
<img alt="Android" src="https://img.shields.io/badge/Android-3DDC84?style=flat-square&logo=android&logoColor=white"/>
<img alt="NDK" src="https://img.shields.io/badge/NDK-0C1E33?style=flat-square&logo=android&logoColor=white"/>
<img alt="App License: Apache-2.0" src="https://img.shields.io/badge/App_License-Apache--2.0-green?style=flat-square"/>
<img alt="Engine License: GPL-3.0" src="https://img.shields.io/badge/Engine_License-GPL--3.0-blue?style=flat-square"/>
</p>

---

## 🙏 감사의 말

**【삼가 고개 숙여 감사】 원본 ORB-SLAM2 코어：**

https://github.com/raulmur/ORB_SLAM2

**【삼가 고개 숙여 감사】 원본 Android ORB-SLAM2 프로젝트：**

https://github.com/Martin20150405/SLAM_AR_Android.git

---

# 🎯 ORB-SLAM2s: Android 공간 컴퓨팅 및 경량 AR 데모

_ORB-SLAM2s의 소문자 's'는 **Smart · Swift · Small**（스마트 · 스위프트 · 스몰）을 의미하며, 기존 ORB-SLAM2에 비해 향상된 지능성, 더 빠른 성능, 더 가벼운 무게를 강조합니다._

이 프로젝트는 소문자 's'를 사용합니다. 대문자 'S' 논문인 ORB-SLAM2S：

```
(Y. Diao, R. Cen, F. Xue and X. Su, "ORB-SLAM2S: A Fast ORB-SLAM2 System
with Sparse Optical Flow Tracking," 2021 13th International Conference
on Advanced Computational Intelligence (ICACI), Wanzhou, China, 2021,
pp. 160-165, doi: 10.1109/ICACI52617.2021.9435915.)
```

는 본 프로젝트와 유사한 성능 최적화 개념을 공유하지만, 그 방법들은 아직 통합되지 않았습니다. 하지만 이 논문은 향후 최적화 방향에 대한 귀중한 참고 자료가 될 수 있습니다. 연구자들의 기여와 공유에 진심으로 감사드립니다.

---

## 📋 프로젝트 개요

**ORB-SLAM2s**는 ORB-SLAM2를 기반으로 한 Android용 확장 공간 컴퓨팅 도구입니다. 실시간 희소 포인트 클라우드 매핑, 지도 저장/로드 및 재로컬라이제이션 매칭을 지원합니다. 컴퓨터 비전, 관성 항법(IMU), 증강 현실(AR) 기술을 결합함으로써 이 프로젝트는 모바일 기기용으로 안정적인 **6DoF**(6자유도) 공간 포지셔닝을 제공합니다.

### 🤔 왜 ORB-SLAM3 대신 ORB-SLAM2인가요?

- **경량 설계**：더 적은 의존성과 간소화된 코드로, 모바일 플랫폼에서의 컴파일 및 배포가 더 용이합니다.
- **IMU 및 VIO 지원에 관하여**：
  - **ORB-SLAM3의 높은 장벽**：공식 구현의 VIO는 **타이트하게 결합(tightly coupled)**되어 있어 고품질 IMU와 엄격한 **카메라-IMU 타임스탬프 동기화**가 필요합니다. 이는 로봇 공학에서는 일반적이지만, Android 휴대폰의 표준 API로는 "즉시 사용(out of the box)"하기 어렵습니다.
  - **Android 현황**：대부분의 기존 Android 기기는 카메라와 IMU 수집이 비동기식이며, 통합된 하드웨어 동기화 프레임워크가 부족하고, 소비자 등급 IMU는 노이즈/드리프트가 큽니다. 엄격한 보정과 동기화가 없으면 VIO는 순수 시각 SLAM보다 발산하기 쉽습니다. Android 11 이상의 버전에서만 SENSOR_TIMESTAMP 메서드를 사용할 수 있습니다.
- **낮은 리소스 소비**：ORB-SLAM3에 비해 CPU 및 RAM 요구 사항이 낮습니다.
- **실용적인 효율성**：단안 카메라 전용 시나리오에서 표준 모바일 사용 사례에 대해 ORB-SLAM3와 비교할 만한 성능을 보입니다.

---

## ✨ 핵심 기능

- **🗺️ 포인트 클라우드 SLAM 매핑** —— 단안 카메라 입력 기반의 실시간 희소 매핑
- **💾 지도 지속성** —— 로컬 저장소에 지도 저장 및 향후 세션을 위해 다시 로드
- **🎯 재로컬라이제이션 및 매칭** —— 기존 지도 로드 시 자세 추정 및 특징 매칭
- **📊 신뢰도 시각화** —— 현재 프레임과 로드된 지도 간의 키포인트 추적 및 매칭 통계
- **📐 평면 감지** —— 현재 자세와 포인트 클라우드 데이터 기반의 바닥/표면 감지
- **🎨 네이티브 AR 렌더링** —— **cgltf** 및 OpenGL ES 기반 고성능 3D 렌더링, 대용량 GLB/glTF 모델의 초고속 로딩 및 감지된 평면 위 배치·상호작용 지원
- **🌑 어두운 프레임 감지** —— SLAM 스레드 블로킹 방지를 위해 어두운 프레임 자동 건너뛰기
- **🖱️ AR 오브젝트 관리** —— 3D 객체 배치, 핀치 제스처로 확대/축소 및 다중 지도 앵커 라이프사이클 관리
- **🧭 3DOF 방향 추적** —— 내장 기기 센서를 이용한 3자유도 방향 추적, 다단계 대체 소스 지원(회전 벡터 / 게임 회전 벡터 / 가속도계 + 자력계 / 자이로스코프 적분 / 중력 벡터만)으로 단안 시각의 일시적 추적 실패나 급격한 회전 시에도 부드럽게 자세 보정
- **📑 다중 지도 지원** —— 여러 지도 파일의 동시 로드 및 매칭
- **🖥️ 크로스 플랫폼 지원** —— Windows, macOS, Linux(룽신 LoongArch64 포함) 및 PlayStation Vita를 위한 독립형 데스크톱/임베디드 실행 및 오프라인 벤치마크 기능 제공

---

## ⚡ 성능 지표

현재 주로 퀄컴 스냅드래곤 플랫폼 CPU에서 테스트 중입니다：

| SoC                      | 장치                           | 성능                  |
| ------------------------ | ------------------------------ | --------------------- |
| Snapdragon 8 Elite       | Xiaomi 15                      | 30 FPS                |
| Snapdragon 8 Gen 3       | Redmi K80                      | 30 FPS                |
| Snapdragon 8 Gen 2       | Xiaomi 13 Pro                  | 30 FPS                |
| Snapdragon 8+ Gen 1      | Redmi K60                      | 30 FPS                |
| Snapdragon 870           | Xiaomi 10S                     | 30 FPS                |
| Snapdragon 7s Gen 2      | Redmi Pad Pro                  | 30 FPS                |
| Snapdragon 6s Gen 2      | Redmi Pad 2 SE 4G              | 30 FPS                |
| Snapdragon 765G 5G       | vivo iQOO Z1x                  | 30 FPS                |
| Snapdragon 835           | Xiaomi 6                       | 20-30 FPS             |
| Snapdragon AR1 Gen 1     | Rokid Glass3 ENTERPRISE        | 30 FPS                |
| MediaTek Dimensity 6300  | Lenovo Xiaoxin Pad 11          | 20-30 FPS             |
| UNISOC W527              | Chaodai CD12MAX (스마트워치)   | 10 FPS (프레임 고정)  |

### 🌑 어두운 프레임 감지

원활한 사용자 경험을 보장하기 위해 시스템은 노출 수준을 모니터링합니다. 환경이 너무 어두운 경우, SLAM 추적은 계산 지연과 "로스트" 상태를 피하기 위해 일시 중지됩니다.

---

## ✅ 진행 상황 추적기

- [x] 희소 포인트 클라우드 SLAM 매핑
- [x] 지도 저장 / 로드 기능
- [x] 재로컬라이제이션 매칭
- [x] 네이티브 AR 렌더링 엔진
- [x] 어두운 프레임 건너뛰기 로직
- [x] 3D AR 오브젝트 관리 및 다중 지도 앵커 라이프사이클 유지
- [x] 다중 지도 파일의 동시 로드 및 매칭
- [x] 3DoF 융합 센서 보조 추적
- [x] 크로스 플랫폼 독립 실행 및 벤치마크(Windows / macOS / Linux / LoongArch64 / PS Vita)

## 🗺️ 향후 로드맵

- [ ] 매핑 속도 및 초기화 개선
- [ ] AR 안정성 및 6DoF 강건성 향상
- [ ] 더 높은 프레임 속도를 위한 렌더링 파이프라인 최적화
- [ ] 센서 퓨전 심화（VIO —— 시각 관성 주행 거리 측정）
- [ ] SLAM 주파수 다운샘플링 및 적응형 노이즈 처리
- [ ] 정밀 센서 게이팅 로직
- [ ] **Unity3D** 통합

---

## 📦 소스 코드 가져오기

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 감사의 글

이 프로젝트는 다음과 같은 훌륭한 오픈 소스 라이브러리들을 기반으로 구축되었습니다：

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
- [DBoW2](https://github.com/dorian3d/DBoW2)
- [g2o](https://github.com/RainerKuemmerle/g2o)
- [Eigen](http://eigen.tuxfamily.org/)

---

# 📚 ORB-SLAM2

**저자：** [Raul Mur-Artal](http://webdiis.unizar.es/~raulmur/)、[Juan D. Tardos](http://webdiis.unizar.es/~jdtardos/)、[J. M. M. Montiel](http://webdiis.unizar.es/~josemari/) 및 [Dorian Galvez-Lopez](http://doriangalvez.com/) ([DBoW2](https://github.com/dorian3d/DBoW2))

ORB-SLAM2는 **단안**, **스테레오** 및 **RGB-D** 카메라용 실시간 SLAM 라이브러리로, 카메라 궤적과 희소 3D 재구성을 계산합니다(스테레오 및 RGB-D의 경우 실제 스케일로). 루프를 감지하고 카메라를 실시간으로 재로컬라이즈할 수 있습니다. [KITTI 데이터셋](http://www.cvlibs.net/datasets/kitti/eval_odometry.php)에서는 스테레오 또는 단안, [TUM 데이터셋](http://vision.in.tum.de/data/datasets/rgbd-dataset)에서는 RGB-D 또는 단안, [EuRoC 데이터셋](http://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets)에서는 스테레오 또는 단안으로 SLAM 시스템을 실행하는 예제를 제공합니다.

<a href="https://www.youtube.com/embed/ufvPS5wJAx0" target="_blank"><img src="http://img.youtube.com/vi/ufvPS5wJAx0/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>
<a href="https://www.youtube.com/embed/T-9PYCKhDLM" target="_blank"><img src="http://img.youtube.com/vi/T-9PYCKhDLM/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>
<a href="https://www.youtube.com/embed/kPwy8yA4CKM" target="_blank"><img src="http://img.youtube.com/vi/kPwy8yA4CKM/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>

### 📖 관련 출판물

**[단안]** Raúl Mur-Artal, J. M. M. Montiel and Juan D. Tardós. **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. _IEEE Transactions on Robotics,_ vol. 31, no. 5, pp. 1147–1163, 2015. (**2015 IEEE Transactions on Robotics Best Paper Award**). **[PDF](http://webdiis.unizar.es/~raulmur/MurMontielTardosTRO15.pdf)**

**[스테레오 및 RGB-D]** Raúl Mur-Artal and Juan D. Tardós. **ORB-SLAM2: an Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras**. _IEEE Transactions on Robotics,_ vol. 33, no. 5, pp. 1255–1262, 2017. **[PDF](https://128.84.21.199/pdf/1610.06475.pdf)**

**[DBoW2 Place Recognizer]** Dorian Gálvez-López and Juan D. Tardós. **Bags of Binary Words for Fast Place Recognition in Image Sequences**. _IEEE Transactions on Robotics,_ vol. 28, no. 5, pp. 1188–1197, 2012. **[PDF](http://doriangalvez.com/php/dl.php?dlp=GalvezTRO12.pdf)**

---

# 📜 라이선스

## ORB-SLAM2 코어 라이브러리

ORB-SLAM2 코어 라이브러리는 [GPLv3 라이선스](https://github.com/raulmur/ORB_SLAM2/blob/master/LICENSE.txt)에 따라 배포됩니다. 모든 코드/라이브러리 종속성(및 관련 라이선스) 목록은 [Dependencies.md](https://github.com/raulmur/ORB_SLAM2/blob/master/Dependencies.md)를 참조하십시오.

상업적 목적으로 사용하는 폐쇄형 버전의 ORB-SLAM2가 필요한 경우, 저자에게 문의하십시오：orbslam (at) unizar (dot) es.

## 이 프로젝트 (ORB-SLAM2s)

본 프로젝트는 Android IPC 프로세스 격리를 기반으로 한 다중 모듈 라이선스 아키텍처를 채택합니다:

- **`app/` 모듈**: **[Apache License 2.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/app/LICENSE)** (Apache-2.0)에 따라 라이선스가 부여됩니다. UI, 카메라 프리뷰, GLB 모델 렌더링만 포함하며, 소스 코드에 GPL 전용 코드는 없습니다. 서비스 버전(`app-lite`)은 엔진에 전혀 의존하지 않고, 전체 버전은 엔진을 별도 모듈로 링크합니다.
- **IPC 인터페이스**(`app/src/main/java/com/orb/slam2s/ipc/` 및 `ISlamService.aidl`): **Apache-2.0 또는 GPLv3 듀얼 라이선스**(택일, [LICENSE-DUAL.txt](../app/src/main/java/com/orb/slam2s/ipc/LICENSE-DUAL.txt) 참조)입니다. AIDL 프로토콜과 공유 메모리 클라이언트만 포함합니다.
- **`MenthaAR/` 엔진 모듈**: ORB-SLAM2에서 파생되었으며 **[GNU General Public License v3.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/MenthaAR/LICENSE)** (GPLv3)에 따라 라이선스가 부여됩니다. C++ SLAM 핵심 알고리즘, 자세 센서, 자세 융합이 포함되어 있습니다.
- **프로세스 격리**: `app`과 `MenthaAR` 엔진은 별도 프로세스(서비스 버전에서는 별도 APK)에서 실행되며 Binder IPC와 공유 메모리(Ashmem/memfd)로만 데이터를 교환합니다.

### 세 가지 패키지

| 패키지 | 모듈 | applicationId | 라이선스 | 설명 |
|---|---|---|---|---|
| **app**(전체 버전) | `:app` | `com.orb.slam2s` | GPLv3 조건으로 배포(엔진 포함) | 모든 내용을 포함하며 다른 APK 없이 사용 가능 |
| **MenthaAR**(서비스 패키지) | `:MenthaAR-Service` | `com.mentha.ar` | GPLv3 | 서비스 전용이며 런처 진입점이 없음(아이콘은 시스템 설정의 앱 목록에만 표시). 바인딩은 서명 수준 권한으로 보호 |
| **app 서비스 버전**(app-lite) | `:app-lite` | `com.orb.slam2s` | Apache-2.0 | app만 포함하고 엔진 코드는 없음. MenthaAR 서비스 패키지 설치 필요. app 부분을 완전히 분리하여 다른 라이선스에 대응 가능. 서비스 패키지와 동일한 서명 필요 |

전체 버전과 서비스 버전은 `applicationId`가 같아 동시에 설치할 수 없습니다. 빌드 명령: `./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`.

### 서비스 버전 설치

1. 먼저 `MenthaAR` 서비스 패키지를 설치한 뒤 app 서비스 버전을 설치합니다(동일한 서명 필요).
2. 제조사 자동 시작 관리 기능이 있는 기기에서는 한 번도 실행된 적 없는 서비스가 차단될 수 있습니다. 이 경우 앱이 안내 메시지를 표시하고 해당 설정 화면을 엽니다. **MenthaAR**(앱과 같은 아이콘의 항목)의 자동 시작을 허용한 뒤 앱으로 돌아오세요.

### App 배포

이 저장소에서 빌드된 전체 버전 `app` APK에는 런타임 의존성으로 GPLv3 엔진(`MenthaAR`)이 포함됩니다. 이 APK를 배포하는 경우 엔진에 대해 GPLv3 의무를 준수해야 합니다. 즉, `MenthaAR`의 해당 소스 코드(또는 소스 제공에 대한 서면 제안)를 제공하고, GPLv3 라이선스 전문을 포함하며, 수정한 내용을 표시해야 합니다. `app/`의 Apache-2.0 파일은 저작권 및 NOTICE 요구 사항을 유지합니다. `app/`의 Apache-2.0 라이선스는 GPLv3 엔진에 추가 제한을 부과할 수 없습니다. 서비스 버전의 경우 `app-lite`(Apache-2.0)에는 엔진 코드가 없습니다. `MenthaAR` 서비스 APK는 GPLv3만으로 라이선스되며, 이를 배포할 때도 동일한 GPLv3 의무(`MenthaAR` 소스 코드 제공, 라이선스 전문 첨부, 수정 사항 표시)가 따릅니다.

> 이 섹션은 요약이며 법률 자문이 아닙니다. 상업적 배포 전에 변호사와 상담하십시오.

자세한 내용은 [LICENSE](../LICENSE), [app/LICENSE](../app/LICENSE) 및 [MenthaAR/LICENSE](../MenthaAR/LICENSE) 파일을 참조하십시오.

프로젝트 협업 또는 기타 분야 협력 문의는 **OlscStudio@outlook.com**으로 연락 주십시오.

## 타사 종속성 및 라이선스

이 프로젝트는 뛰어난 여러 오픈 소스 타사 라이브러리에 의존합니다. 당사는 각각의 오픈 소스 라이선스를 엄격하게 준수합니다：

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 라이선스**. 엔진은 더 이상 OpenCV를 링크하지 않으며, `mcv/`의 일부 알고리즘(Jacobi SVD, 쌍선형 리사이즈, FAST 구조, PnP RANSAC 흐름)은 Apache-2.0 구현을 따릅니다.
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause 라이선스**. 빠르고 확장 가능한 이미지 매칭에 사용됩니다.
- **[DBoW2](https://github.com/dorian3d/DBoW2)** —— **BSD 라이선스**. 기본 어휘 벡터 및 특징 매칭 구조에 사용됩니다.
- **[g2o](https://github.com/RainerKuemmerle/g2o)** —— **BSD 라이선스**(핵심 구성 요소). 비선형 최적화에 사용됩니다.
- **[Eigen3](http://eigen.tuxfamily.org/)** —— **MPL2 (Mozilla Public License v2.0)**. 행렬 연산 및 대수 계산에 사용됩니다.
- **[cgltf](https://github.com/jkuhlmann/cgltf)** —— **MIT 라이선스**. app 모듈에서 3D 모델을 네이티브 방식으로 고성능 로드하기 위한 단일 파일 C 언어 glTF 2.0 / GLB 파서.

타사 라이선스와 관련된 문제는 각각의 공식 리포지토리를 참조하십시오.

### 📝 학술적 인용

학술 작업에서 ORB-SLAM2(단안)를 사용하는 경우, 다음을 인용하십시오：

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

학술 작업에서 ORB-SLAM2(스테레오 또는 RGB-D)를 사용하는 경우, 다음을 인용하십시오：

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

이 Android 어댑테이션(ORB-SLAM2s)을 학술 작업에서 사용하는 경우, 적절히 이 오픈소스 URL을 기재하십시오.

---

# ⚙️ 필수 조건

## mcv (자체 비전 라이브러리)

SLAM 엔진은 OpenCV에 의존하지 않습니다. 행렬, 특징점, 이미지 리사이즈/경계 확장/그레이 변환, FAST-9, SVD/고유값 분해, EPnP + RANSAC, Rodrigues는 `MenthaAR/src/main/cpp/mcv/`(순수 C++11, CPU 전용 명령 없음)에서 구현되며 Android, Linux, Windows, macOS, PS Vita가 공유합니다. OpenCV는 데스크톱 데모의 영상 캡처와 UI에만 사용합니다.

## HBST（Hierarchical Bag of Scalable Trees）

빠르고 확장 가능한 이미지 매칭을 위해 [srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)를 통합했습니다. 기존 DBoW2에 비해 루프 클로징 및 재로컬라이제이션 성능이 크게 향상되었습니다.

## Eigen3

g2o에 필요합니다(아래 참조). 다운로드 및 설치 지침은 다음에서 찾을 수 있습니다：http://eigen.tuxfamily.org

## DBoW2 및 g2o（Thirdparty 폴더에 포함됨）

장소 인식에는 수정된 [DBoW2](https://github.com/dorian3d/DBoW2), 비선형 최적화에는 수정된 [g2o](https://github.com/RainerKuemmerle/g2o) 라이브러리를 사용합니다. 수정된 두 라이브러리(BSD 라이선스)는 _Thirdparty_ 폴더에 포함되어 있습니다.

---

# 💻 크로스 플랫폼 지원 (Desktop & Embedded)

Android 기기 외에도, 본 프로젝트는 동일한 핵심 SLAM 알고리즘을 공유하는 데스크톱 및 휴대용 기기를 위한 독립형 SLAM 데모와 오프라인 벤치마크 도구를 `MenthaAR/src/main/cpp/Thirdparty_Platforms/`에서 제공합니다:

| 플랫폼               | 디렉터리                                                                      | 설명                                                                                                                        |
| :------------------- | :---------------------------------------------------------------------------- | :-------------------------------------------------------------------------------------------------------------------------- |
| **Windows**          | [`windows/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/windows/Readme.md) | MSVC/MinGW 지원, AVX2 SIMD 가속 활성화, 실시간 카메라 SLAM 및 오프라인 비디오 벤치마크 지원                                 |
| **Ubuntu / Linux**   | [`ubuntu/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/ubuntu/Readme.md)   | x86_64, aarch64 및 중국산 룽신 **LoongArch64** 아키텍처 지원                                                                |
| **macOS**            | [`mac/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/mac/Readme.md)         | Apple Silicon(arm64, NEON) 및 Intel(x86_64, AVX2) 네이티브 지원, AVFoundation 및 Cocoa GUI 통합                             |
| **PlayStation Vita** | [`psvita/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/psvita/Readme.md)   | VitaSDK 기반 휴대용 콘솔용 실험적 단안 SLAM, 전후면 카메라 실시간 트래킹, 포인트 클라우드 렌더링 및 바이너리 지도 저장 지원 |

---

# 🧭 관성 항법(IMU) 및 센서 퓨전 정보

참고 연구 프로젝트: https://github.com/Olsc/Android_3dof

위 연구를 바탕으로 본 프로젝트는 내장 센서 3DoF 자세 추정 및 센서 보조 트래킹을 통합 구현하였습니다:
- **다단계 센서 폴백 전략**: `TYPE_ROTATION_VECTOR`를 최우선으로 사용하며, 지자기 센서가 없는 기기에서는 `TYPE_GAME_ROTATION_VECTOR`로 자동 대체됩니다. 복합 센서가 없는 경우 가속도계+지자기계 또는 자이로스코프 수치 적분과 상보 필터를 통해 자세를 계산하며, 자이로스코프가 없는 기기에서는 중력 벡터만으로 피치와 롤을 계산하는 최종 폴백을 통해 광범위한 Android 기기 호환성을 보장합니다.
- **SLAM 자세 보정**: 급격한 카메라 회전이나 시야 차폐로 인해 단안 시각 트래킹이 일시적으로 중단되었을 때, 센서 회전량을 활용하여 자세 추측 항법(Dead Reckoning)과 연속성 스무딩을 제공하여 AR 흔들림을 방지합니다.
- **향후 계획**: 하드웨어 타임스탬프 동기화를 적용한 긴밀 결합 시각 관성 주행계(VIO)는 지속적으로 연구 및 개발 진행 중입니다.

---

# 🧮 이론적 계산 복잡도

![benchmark](workload_benchmark_tools/benchmark_workload.svg)

---

# 🐳 마스코트

<div align="center">

![Mascot](img/mascot-q.png)

_캐릭터: 박하_

</div>

---

<br>

# ♥ 기여자

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)
