![Banner](img/banner_1.svg)
![Banner](img/banner_2.png)

<div align="center">

[简体中文](README_zh.md) · [English](../README.md) · [Русский](README_ru.md) · [한국어](README_ko.md) · [日本語](README_ja.md)

</div>

---

<div align="center">

# 🌿 박하AR

**모바일 기기를 위한 범용 증강 현실 솔루션**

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

## 📋 프로젝트 개요

**박하AR(ORB-SLAM2s)**은 스마트폰 등 모바일 기기를 위한 범용 증강 현실(AR) 솔루션입니다. 영상 기반 검출과 위치 추정을 핵심으로 하며, 원칙적으로 카메라가 탑재된 모든 Android 기기에서 동작할 수 있습니다. 주요 기능으로는 공간 스캔, 평면 검출, 저장된 지도를 이용한 재로컬라이제이션이 있습니다.

**환경 적응**

자동차가 주행 상황에 따라 기어를 바꾸듯, 박하AR은 상황에 맞춰 추적 모드를 자동으로 전환합니다. 카메라 영상이 제한적일 때는 기기 내 센서로 위치 추정을 보완합니다. 휴대전화마다 센서 제조사와 정확도가 달라 기기별 조정 없이 안정적인 **6DoF**(6자유도) 추적 성능을 얻기 어렵습니다. 포인트 클라우드 추적이 끊기면 더 안정적인 **3DoF**(3자유도) 모드로 자동 전환합니다.

**설계 목표**

AR의 시각적 품질, 안정성, 응답성을 우선합니다. 지도 작성이나 루프 폐쇄 검출과 같은 전통적인 SLAM 기능의 비중은 줄였습니다.

Windows, Linux, macOS에서 실행되며 여러 CPU 명령어 집합을 지원합니다. 핵심 알고리즘은 ORB-SLAM2를 참고했으며 엔진에는 동일한 GPLv3 라이선스를 적용합니다. 자세한 내용은 아래의 플랫폼 및 라이선스 항목을 참고하세요.

---

## ✨ 핵심 기능

- **🗺️ 공간 스캔** —— 단안 카메라로 실시간 희소 포인트 클라우드 생성
- **💾 지도 지속성** —— 로컬 저장소에 지도 저장 및 향후 세션을 위해 다시 로드
- **🎯 재로컬라이제이션 및 매칭** —— 기존 지도 로드 시 자세 추정 및 특징 매칭
- **📊 지도 통계 및 관리** —— 실시간 키프레임 / 지도 포인트 수 통계, 평면 플래그 및 AR 정보 메타데이터가 포함된 지도 목록 관리
- **📐 평면 감지** —— 현재 자세와 포인트 클라우드 데이터 기반의 바닥/표면 감지
- **🎨 네이티브 AR 렌더링** —— **cgltf**와 OpenGL ES로 내장 GLB 모델을 렌더링하고 감지된 평면 위에 배치
- **🖱️ AR 오브젝트 관리** —— 3D 객체 배치, 핀치 제스처로 확대/축소 및 다중 지도 앵커 라이프사이클 관리
- **📑 다중 지도 지원** —— 여러 지도 파일의 동시 로드 및 매칭

---

## 🎬 커뮤니티 우수 사례

**스마트폰용 AR 가상 펫 (VRM 모델)** · [샤오홍슈에서 영상 보기](https://xhslink.com/o/3alHeebbdmw)

<a href="https://xhslink.com/o/3alHeebbdmw">
  <img src="https://sns-na-i1.xhscdn.com/1040g2sg327sd82bo766g5o0gr8fg8utejmsoclg?imageView2/2/w/1080/format/jpg" alt="스마트폰용 AR 가상 펫 영상 썸네일" width="280">
</a>

---

## 📱 테스트한 Android 기기

아래 테스트 결과는 참고용입니다.

| SoC                      | 장치                             | 기록된 FPS               |
| ------------------------ | ------------------------------ | --------------------- |
| Snapdragon 8 Elite       | Xiaomi 15                      | 30 FPS                |
| Snapdragon 8 Gen 3       | Redmi K80                      | 30 FPS                |
| Snapdragon 8 Gen 2       | Xiaomi 13 Pro                  | 30 FPS                |
| Snapdragon 8+ Gen 1      | Redmi K60                      | 30 FPS                |
| Snapdragon 870           | Xiaomi 10S                     | 30 FPS                |
| Snapdragon 7s Gen 2      | Redmi Pad Pro                  | 30 FPS                |
| Snapdragon 6s Gen 2      | Redmi Pad 2 SE 4G              | 30 FPS                |
| Snapdragon 765G 5G       | vivo iQOO Z1x                  | 30 FPS                |
| Snapdragon 845           | Google Pixel 3                 | 30 FPS                |
| Snapdragon 835           | Xiaomi 6                       | 30 FPS                |
| Snapdragon AR1 Gen 1     | Rokid Glass3 ENTERPRISE        | 30 FPS                |
| MediaTek Dimensity 6300  | Lenovo Xiaoxin Pad 11          | 30 FPS                |
| UNISOC W527              | Chaodai CD12MAX (스마트워치)        | 10 FPS (프레임 고정)       |

---

## 🗺️ 향후 로드맵

- [ ] 매핑 속도 및 초기화 개선
- [ ] AR 안정성 및 6DoF 강건성 향상
- [ ] 더 높은 프레임 속도를 위한 렌더링 파이프라인 최적화
- [ ] 센서 퓨전 심화（VIO —— 시각 관성 주행 거리 측정）
- [ ] SLAM 주파수 다운샘플링 및 적응형 노이즈 처리
- [ ] 정밀 센서 게이팅 로직
- [ ] 어두운 / 저품질 프레임 감지 및 자동 건너뛰기
- [ ] **Unity3D** 통합

---

## 📦 소스 코드 가져오기

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 감사의 글

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
- [원본 Android 포팅 프로젝트](https://github.com/Martin20150405/SLAM_AR_Android.git)

---

# 📜 라이선스

## ORB-SLAM2 코어 라이브러리

ORB-SLAM2 코어 라이브러리는 [GPLv3 라이선스](https://github.com/raulmur/ORB_SLAM2/blob/master/LICENSE.txt)에 따라 배포됩니다. 모든 코드/라이브러리 종속성(및 관련 라이선스) 목록은 [Dependencies.md](https://github.com/raulmur/ORB_SLAM2/blob/master/Dependencies.md)를 참조하십시오.

상업적 목적으로 사용하는 폐쇄형 버전의 ORB-SLAM2가 필요한 경우, 저자에게 문의하십시오：orbslam (at) unizar (dot) es.

## 이 프로젝트 (ORB-SLAM2s)

- **`app/` 모듈**: **[Apache License 2.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/app/LICENSE)** (Apache-2.0). UI, 카메라 미리보기, GLB 렌더링을 담당합니다.
- **IPC 인터페이스**(`app/src/main/java/com/orb/slam2s/ipc/` 및 `ISlamService.aidl`): **Apache-2.0 또는 GPLv3 듀얼 라이선스**(택일, [LICENSE-DUAL.txt](../app/src/main/java/com/orb/slam2s/ipc/LICENSE-DUAL.txt) 참조)입니다. AIDL 프로토콜과 공유 메모리 클라이언트만 포함합니다.
- **`MenthaAR/` 엔진 모듈**: ORB-SLAM2에서 파생되었으며 **[GNU General Public License v3.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/MenthaAR/LICENSE)** (GPLv3)에 따라 라이선스가 부여됩니다. C++ SLAM 핵심 알고리즘, 자세 센서, 자세 융합이 포함되어 있습니다.
- **프로세스 격리**: `app`과 `MenthaAR` 엔진은 별도 프로세스(서비스 버전에서는 별도 APK)에서 실행되며 Binder IPC와 공유 메모리(Ashmem/memfd)로만 데이터를 교환합니다.

### 세 가지 패키지

| 패키지                           | 모듈                  | applicationId    | 라이선스                 | 설명                                       |
| ----------------------------- | ------------------- | ---------------- | -------------------- | ---------------------------------------- |
| **app**(전체 버전)                | `:app`              | `com.orb.slam2s` | GPLv3 조건으로 배포(엔진 포함) | 모든 내용을 포함하며 다른 APK 없이 사용 가능              |
| **MenthaAR-Service**(서비스 패키지) | `:MenthaAR-Service` | `com.mentha.ar`  | GPLv3                | 런처 항목이 없는 서비스입니다. 바인딩에는 서명 수준 권한이 필요합니다. |
| **app 서비스 버전**(app-lite)      | `:app-lite`         | `com.orb.slam2s` | Apache-2.0           | MenthaAR-Service용 클라이언트.                 |

전체 버전과 서비스 버전은 `applicationId`가 같아 동시에 설치할 수 없습니다. 빌드 명령: `./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`.

### 서비스 버전 설치

1. 먼저 `MenthaAR-Service` 서비스 패키지를 설치한 뒤 app 서비스 버전을 설치합니다(동일한 서명 필요).
2. 제조사 자동 시작 관리 기능이 있는 기기에서는 한 번도 실행된 적 없는 서비스가 차단될 수 있습니다. 이 경우 앱이 안내 메시지를 표시하고 해당 설정 화면을 엽니다. **MenthaAR-Service**의 자동 시작을 허용한 뒤 앱으로 돌아오세요.

### App 배포

`app` 또는 `MenthaAR-Service`를 배포할 때는 GPLv3에 따라 `MenthaAR` 엔진의 해당 소스 코드(또는 소스 제공에 대한 서면 제안)와 GPLv3 전문을 제공하고 수정 사항을 표시해야 합니다. `app/`의 Apache-2.0 파일에 있는 저작권 및 NOTICE 정보를 유지하고 엔진에 추가 제한을 부과하지 마십시오.

> 이 섹션은 요약이며 법률 자문이 아닙니다. 상업적 배포 전에 변호사와 상담하십시오.

자세한 내용은 [LICENSE](../LICENSE), [app/LICENSE](../app/LICENSE) 및 [MenthaAR/LICENSE](../MenthaAR/LICENSE) 파일을 참조하십시오.

프로젝트 협업 또는 기타 분야 협력 문의는 **OlscStudio@outlook.com**으로 연락 주십시오.

## 타사 종속성 및 라이선스

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 라이선스**. 엔진은 더 이상 OpenCV를 링크하지 않으며, `mcv/`의 일부 알고리즘(Jacobi SVD, 쌍선형 리사이즈, FAST 구조, PnP RANSAC 흐름)은 Apache-2.0 구현을 따릅니다.
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause 라이선스**. 빠르고 확장 가능한 이미지 매칭에 사용됩니다.
- **[g2o](https://github.com/RainerKuemmerle/g2o)** —— **BSD 라이선스**(핵심 구성 요소). 비선형 최적화에 사용됩니다.
- **[Eigen3](http://eigen.tuxfamily.org/)** —— **MPL2 (Mozilla Public License v2.0)**. 행렬 연산 및 대수 계산에 사용됩니다.
- **[cgltf](https://github.com/jkuhlmann/cgltf)** —— **MIT 라이선스**. app 모듈에서 3D 모델을 네이티브 방식으로 고성능 로드하기 위한 단일 파일 C 언어 glTF 2.0 / GLB 파서.

### mcv

행렬, 특징점, 이미지 리사이즈/경계 확장/그레이 변환, FAST-9, SVD/고유값 분해, EPnP + RANSAC, Rodrigues는 `MenthaAR/src/main/cpp/mcv/`(순수 C++11, CPU 전용 명령 없음)에서 구현되며 Android, Linux, Windows, macOS, PS Vita가 공유합니다.

### 📝 학술적 인용

**[단안]** Raúl Mur-Artal, J. M. M. Montiel and Juan D. Tardós. **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. _IEEE Transactions on Robotics,_ vol. 31, no. 5, pp. 1147–1163, 2015. (**2015 IEEE Transactions on Robotics Best Paper Award**). **[PDF](http://webdiis.unizar.es/~raulmur/MurMontielTardosTRO15.pdf)**

**[스테레오 및 RGB-D]** Raúl Mur-Artal and Juan D. Tardós. **ORB-SLAM2: an Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras**. _IEEE Transactions on Robotics,_ vol. 33, no. 5, pp. 1255–1262, 2017. **[PDF](https://128.84.21.199/pdf/1610.06475.pdf)**

**[DBoW2 Place Recognizer]** Dorian Gálvez-López and Juan D. Tardós. **Bags of Binary Words for Fast Place Recognition in Image Sequences**. _IEEE Transactions on Robotics,_ vol. 28, no. 5, pp. 1188–1197, 2012. **[PDF](http://doriangalvez.com/php/dl.php?dlp=GalvezTRO12.pdf)**

<details>
<summary>BibTeX 인용</summary>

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

</details>

이 Android 어댑테이션(ORB-SLAM2s)을 학술 작업에서 사용하는 경우, 적절히 이 오픈소스 URL을 기재하십시오.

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

# 🐳 마스코트

<div align="center">

![Mascot](img/mascot-q.png)

_캐릭터: 박하_

![Banner](img/note2.svg)

_데모: 「박하섬의 모험」_

</div>

---

<br>

# ♥ 기여자

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)