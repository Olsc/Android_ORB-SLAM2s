![Banner](img/banner_1.svg)
![Banner](img/banner_2.png)

<div align="center">

[简体中文](README_zh.md) · [English](../README.md) · [Русский](README_ru.md) · [한국어](README_ko.md) · [日本語](README_ja.md)

</div>

---

<div align="center">

# 🌿 ハッカAR

**モバイル端末向けの汎用拡張現実ソリューション**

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

## 🙏 謝辞

**【謹んで感謝】元の ORB-SLAM2 コア：**

https://github.com/raulmur/ORB_SLAM2

**【謹んで感謝】元の Android ORB-SLAM2 プロジェクト：**

https://github.com/Martin20150405/SLAM_AR_Android.git

---

![Banner](img/note1.svg)

## 📋 プロジェクト概要

**ハッカAR（ORB-SLAM2s）** は、スマートフォンなどのモバイル端末向けの汎用拡張現実（AR）ソリューションです。画像による検出と自己位置推定を中核とし、原理上はカメラを搭載したあらゆる Android 端末で動作します。主な機能には、空間スキャン、平面検出、保存済みマップを用いた再ローカライゼーションがあります。

**トラッキングとフォールバック。** カメラ映像が十分に得られない場合は、端末のセンサーで自己位置推定を補います。センサーのメーカーや精度は機種によって異なるため、機種ごとの調整なしに良好な **6DoF**（6 自由度）トラッキングを得ることは困難です。点群トラッキングが失われると、より安定した **3DoF**（3 自由度）モードに自動で切り替わります。

**設計方針。** AR の表示品質、安定性、応答性を優先し、マッピングやループ閉じ込みなどの従来の SLAM 機能の役割は限定しています。

**対応環境とライセンス。** Windows、Linux、macOS で動作し、複数の CPU 命令セットに対応します。中核アルゴリズムは ORB-SLAM2 を参考にしており、エンジンには同じ GPLv3 ライセンスを適用しています。

---

## ✨ 主要機能

- **🗺️ ポイントクラウド SLAM マッピング** —— 単眼カメラ入力に基づくリアルタイムのスパースマッピング
- **💾 マップの永続化** —— マップをローカルストレージに保存し、将来のセッションで再読み込み可能
- **🎯 再ローカライゼーションとマッチング** —— 既存マップの読み込み時の姿勢推定と特徴マッチング
- **📊 マップ統計と管理** —— リアルタイムのキーフレーム / マップポイント数の統計、平面フラグと AR 情報メタデータ付きのマップ一覧管理
- **📐 平面検出** —— 現在の姿勢とポイントクラウドデータに基づくインテリジェントな床/表面検出
- **🎨 ネイティブ AR レンダリング** —— **cgltf** と OpenGL ES で同梱の GLB モデルを描画し、検出した平面に配置
- **🖱️ AR オブジェクト管理** —— 3D オブジェクトの配置、ピンチジェスチャーによる拡大縮小などのインタラクションをサポートし、マルチマップのアンカーライフサイクルを維持
- **🧭 3DOF 姿勢追跡** —— デバイス内蔵センサーによる 3 自由度の方向追跡。多段フォールバック（ゲーム回転ベクトル / 回転ベクトル / ジャイロ積分 / 加速度計 + 磁力計 / 重力ベクトルのみ）に対応し、単眼トラッキングの一時的な喪失や急な旋回時にスムーズに姿勢を補正
- **📑 マルチマップ対応** —— 複数のマップファイルの同時読み込みとマッチングをサポート
- **🖥️ クロスプラットフォーム対応** —— Windows、macOS、Linux（龍芯 LoongArch64 を含む）、PlayStation Vita などのプラットフォーム向けに、独立したデスクトップ/組み込み実行とオフライン評価機能を提供

---

## 📱 テスト済みの Android 端末

以下のテスト結果は参考値です。

| SoC                      | デバイス                           | 記録された FPS |
| ------------------------ | ---------------------------------- | --------------------- |
| Snapdragon 8 Elite       | Xiaomi 15                          | 30 FPS                |
| Snapdragon 8 Gen 3       | Redmi K80                          | 30 FPS                |
| Snapdragon 8 Gen 2       | Xiaomi 13 Pro                      | 30 FPS                |
| Snapdragon 8+ Gen 1      | Redmi K60                          | 30 FPS                |
| Snapdragon 870           | Xiaomi 10S                         | 30 FPS                |
| Snapdragon 7s Gen 2      | Redmi Pad Pro                      | 30 FPS                |
| Snapdragon 6s Gen 2      | Redmi Pad 2 SE 4G                  | 30 FPS                |
| Snapdragon 765G 5G       | vivo iQOO Z1x                      | 30 FPS                |
| Snapdragon 835           | Xiaomi 6                           | 30 FPS                |
| Snapdragon AR1 Gen 1     | Rokid Glass3 ENTERPRISE            | 30 FPS                |
| MediaTek Dimensity 6300  | Lenovo Xiaoxin Pad 11              | 30 FPS                |
| UNISOC W527              | Chaodai CD12MAX (スマートウォッチ) | 10 FPS (フレーム固定) |

---

## ✅ 進捗トラッカー

- [x] スパースポイントクラウド SLAM マッピング
- [x] マップ保存 / 読み込み機能
- [x] 再ローカライゼーションマッチング
- [x] ネイティブ AR レンダリングエンジン
- [x] 3D AR オブジェクト管理とマルチマップアンカーのライフサイクル維持
- [x] 複数マップファイルの同時読み込みとマッチング
- [x] 3DoF 融合センサー補助追跡
- [x] クロスプラットフォームスタンドアロン実行とベンチマーク（Windows / macOS / Linux / 龍芯 / PS Vita 等）

## 🗺️ 今後のロードマップ

- [ ] マッピング速度と初期化の改善
- [ ] AR の安定性と 6DoF の堅牢性の強化
- [ ] より高いフレームレートのためのレンダリングパイプラインの最適化
- [ ] センサーフュージョンの深化（VIO —— Visual Inertial Odometry）
- [ ] SLAM 周波数のダウンサンプリングと適応ノイズ処理
- [ ] センサーゲーティングロジックの改良
- [ ] 暗い／低品質フレームの検出と自動スキップ
- [ ] **Unity3D** との統合

---

## 📦 ソースコードを取得

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 謝辞

このプロジェクトは、以下の優れたオープンソースライブラリに基づいて構築されています：

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
- [g2o](https://github.com/RainerKuemmerle/g2o)
- [Eigen](http://eigen.tuxfamily.org/)

---

# 📚 ORB-SLAM2

**著者：** [Raul Mur-Artal](http://webdiis.unizar.es/~raulmur/)、[Juan D. Tardos](http://webdiis.unizar.es/~jdtardos/)、[J. M. M. Montiel](http://webdiis.unizar.es/~josemari/) および [Dorian Galvez-Lopez](http://doriangalvez.com/) ([DBoW2](https://github.com/dorian3d/DBoW2))

ORB-SLAM2 は、**単眼**、**ステレオ**、および **RGB-D** カメラ用のリアルタイム SLAM ライブラリであり、カメラの軌跡とスパース 3D 再構成（ステレオおよび RGB-D では真のスケールで）を計算します。ループを検出し、リアルタイムでカメラを再ローカライズできます。[KITTI データセット](http://www.cvlibs.net/datasets/kitti/eval_odometry.php)ではステレオまたは単眼、[TUM データセット](http://vision.in.tum.de/data/datasets/rgbd-dataset)では RGB-D または単眼、[EuRoC データセット](http://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets)ではステレオまたは単眼で SLAM システムを実行するサンプルを提供しています。

<a href="https://www.youtube.com/embed/ufvPS5wJAx0" target="_blank"><img src="http://img.youtube.com/vi/ufvPS5wJAx0/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>
<a href="https://www.youtube.com/embed/T-9PYCKhDLM" target="_blank"><img src="http://img.youtube.com/vi/T-9PYCKhDLM/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>
<a href="https://www.youtube.com/embed/kPwy8yA4CKM" target="_blank"><img src="http://img.youtube.com/vi/kPwy8yA4CKM/0.jpg" alt="ORB-SLAM2" width="240" height="180" border="10" /></a>

### 📖 関連出版物

**[単眼]** Raúl Mur-Artal, J. M. M. Montiel and Juan D. Tardós. **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. _IEEE Transactions on Robotics,_ vol. 31, no. 5, pp. 1147–1163, 2015. (**2015 IEEE Transactions on Robotics Best Paper Award**). **[PDF](http://webdiis.unizar.es/~raulmur/MurMontielTardosTRO15.pdf)**

**[ステレオおよび RGB-D]** Raúl Mur-Artal and Juan D. Tardós. **ORB-SLAM2: an Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras**. _IEEE Transactions on Robotics,_ vol. 33, no. 5, pp. 1255–1262, 2017. **[PDF](https://128.84.21.199/pdf/1610.06475.pdf)**

**[DBoW2 Place Recognizer]** Dorian Gálvez-López and Juan D. Tardós. **Bags of Binary Words for Fast Place Recognition in Image Sequences**. _IEEE Transactions on Robotics,_ vol. 28, no. 5, pp. 1188–1197, 2012. **[PDF](http://doriangalvez.com/php/dl.php?dlp=GalvezTRO12.pdf)**

---

# 📜 ライセンス

## ORB-SLAM2 コアライブラリ

ORB-SLAM2 コアライブラリは [GPLv3 ライセンス](https://github.com/raulmur/ORB_SLAM2/blob/master/LICENSE.txt)の下でリリースされています。すべてのコード/ライブラリ依存関係（および関連ライセンス）のリストについては、[Dependencies.md](https://github.com/raulmur/ORB_SLAM2/blob/master/Dependencies.md) を参照してください。

商用目的での非オープンソース版 ORB-SLAM2 については、著者に連絡してください：orbslam (at) unizar (dot) es。

## このプロジェクト (ORB-SLAM2s)

本プロジェクトは、Android IPC プロセス分離に基づくマルチモジュール・ライセンスアーキテクチャを採用しています：

- **`app/` モジュール**: **[Apache License 2.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/app/LICENSE)** (Apache-2.0) の下でライセンスされています。UI、カメラプレビュー、GLB モデルのレンダリングのみを含みます。ソースコードに GPL-only のコードは含まれません。サービス版（`app-lite`）はエンジンにまったく依存せず、フル版ではエンジンを独立したモジュールとしてリンクします。
- **IPC インターフェース**（`app/src/main/java/com/orb/slam2s/ipc/` と `ISlamService.aidl`）: **Apache-2.0 または GPLv3 のデュアルライセンス**（いずれかを選択、[LICENSE-DUAL.txt](../app/src/main/java/com/orb/slam2s/ipc/LICENSE-DUAL.txt) を参照）です。AIDL プロトコルと共有メモリクライアントのみを含みます。
- **`MenthaAR/` エンジンモジュール**: ORB-SLAM2 から派生し、**[GNU General Public License v3.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/MenthaAR/LICENSE)** (GPLv3) の下でライセンスされています。C++ SLAM コアアルゴリズム、姿勢センサー、姿勢融合が含まれます。
- **プロセス分離**: `app` と `MenthaAR` エンジンは独立したプロセス（サービス版では別々の APK）で実行され、Binder IPC と共有メモリ（Ashmem/memfd）のみでデータを交換します。

### 3 種類のパッケージ

| パッケージ | モジュール | applicationId | ライセンス | 説明 |
|---|---|---|---|---|
| **app**（フル版） | `:app` | `com.orb.slam2s` | GPLv3 の条件で配布（エンジンを含む） | すべてを含み、他の APK なしで利用可能 |
| **MenthaAR-Service**（サービスパッケージ） | `:MenthaAR-Service` | `com.mentha.ar` | GPLv3 | サービスのみ。ランチャーからの起動口はなく（アイコンはシステム設定のアプリ一覧にのみ表示）、バインドは署名レベル権限で保護 |
| **app サービス版**（app-lite） | `:app-lite` | `com.orb.slam2s` | Apache-2.0 | app のみでエンジンコードを含まず、MenthaAR サービスパッケージのインストールが必要。app 部分を完全に分離でき、異なるライセンスに対応可能。サービスパッケージと同じ署名が必要 |

フル版とサービス版は `applicationId` が同じため、同時にインストールできません。ビルドコマンド: `./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`。

### サービス版のインストール

1. 先に `MenthaAR-Service` サービスパッケージ、続いて app サービス版をインストールします（同じ署名が必要）。
2. メーカー独自の自動起動管理を持つ端末では、一度も起動されていないサービスがブロックされることがあります。その場合、アプリがメッセージを表示して該当する設定画面を開きます。**MenthaAR-Service**の自動起動を許可してからアプリに戻ってください。

### App の配布

このリポジトリからビルドしたフル版 `app` の APK には、ランタイム依存として GPLv3 エンジン（`MenthaAR`）が含まれます。この APK を配布する場合、エンジンについて GPLv3 の義務を果たす必要があります。すなわち、`MenthaAR` の対応するソースコード（またはソース提供の書面による申し出）を提供し、GPLv3 ライセンス全文を同梱し、行った変更を明示してください。`app/` の Apache-2.0 ファイルは、著作権表示と NOTICE の要件を引き続き満たします。`app/` の Apache-2.0 ライセンスは GPLv3 エンジンに追加の制限を課すことはできません。 サービス版については、`app-lite`（Apache-2.0）にはエンジンコードが含まれません。`MenthaAR` サービス APK は GPLv3 のみでライセンスされ、その配布にも同じ GPLv3 の義務（`MenthaAR` のソースコードの提供、ライセンス全文の添付、変更の明示）が伴います。

> 本節は要約であり、法的助言ではありません。商用配布の前に弁護士にご相談ください。

詳細については、[LICENSE](../LICENSE)、[app/LICENSE](../app/LICENSE)、および [MenthaAR/LICENSE](../MenthaAR/LICENSE) を参照してください。

プロジェクトコラボレーションまたはその他の分野の協力に関するお問い合わせは、**OlscStudio@outlook.com** までご連絡ください。

## サードパーティの依存関係とライセンス

このプロジェクトは、いくつかの優れたオープンソースのサードパーティライブラリに依存しています。各々のオープンソースライセンスを厳格に遵守しています：

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 ライセンス**。エンジンは OpenCV をリンクしなくなりました。`mcv/` の一部アルゴリズム（Jacobi SVD、バイリニアリサイズ、FAST の構造、PnP RANSAC の流れ）は Apache-2.0 の実装に準拠しています。
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause ライセンス**。高速でスケーラブルな画像マッチングに使用されます。
- **[g2o](https://github.com/RainerKuemmerle/g2o)** —— **BSD ライセンス**（コアコンポーネント）。非線形最適化に使用されます。
- **[Eigen3](http://eigen.tuxfamily.org/)** —— **MPL2 (Mozilla Public License v2.0)**。行列演算および代数計算に使用されます。
- **[cgltf](https://github.com/jkuhlmann/cgltf)** —— **MIT ライセンス**。app モジュールで 3D モデルをネイティブかつ高速に読み込むためのシングルファイル C 言語 glTF 2.0 / GLB パーサー。

サードパーティライセンスに関する問題については、それぞれの公式リポジトリを参照してください。

### 📝 学術的引用

学術的研究で ORB-SLAM2（単眼）を使用する場合は、以下のように引用してください：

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

学術的研究で ORB-SLAM2（ステレオまたは RGB-D）を使用する場合は、以下のように引用してください：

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

この Android アダプテーション（ORB-SLAM2s）を学術的研究で使用する場合は、適切にこのオープンソース URL を記載してください。

---

# ⚙️ SLAM エンジンの依存関係

## mcv

SLAM エンジンは OpenCV に依存しません。行列、特徴点、画像のリサイズ/境界拡張/グレー変換、FAST-9、SVD/固有値分解、EPnP + RANSAC、Rodrigues は `MenthaAR/src/main/cpp/mcv/`（純 C++11、CPU 固有命令なし）で実装され、Android・Linux・Windows・macOS・PS Vita で共通です。

## HBST（Hierarchical Bag of Scalable Trees）

ループ検出と再ローカライゼーションの画像マッチングに [srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst) を使用しています。

## Eigen3

g2o に必要です（下記参照）。ダウンロードおよびインストール手順は以下にあります：http://eigen.tuxfamily.org

## g2o（Thirdparty フォルダに含まれています）

非線形最適化には修正版の [g2o](https://github.com/RainerKuemmerle/g2o) ライブラリを使用しています。この修正版ライブラリ（BSD ライセンス）は _Thirdparty_ フォルダに含まれています。

---

# 💻 クロスプラットフォーム対応 (Desktop & Embedded)

Android 端末に加え、本プロジェクトでは `MenthaAR/src/main/cpp/Thirdparty_Platforms/` にデスクトップおよび携帯ゲーム機向けプラットフォームのスタンドアロン SLAM 実装とオフラインベンチマークツールを提供しており、同一のコア SLAM アルゴリズムを共有しています：

| プラットフォーム     | ディレクトリ                                                                  | 説明                                                                                                                        |
| :------------------- | :---------------------------------------------------------------------------- | :-------------------------------------------------------------------------------------------------------------------------- |
| **Windows**          | [`windows/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/windows/Readme.md) | MSVC/MinGW をサポートし、AVX2 SIMD 命令セットを有効化。リアルタイムカメラ SLAM およびオフライン動画ベンチマークに対応       |
| **Ubuntu / Linux**   | [`ubuntu/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/ubuntu/Readme.md)   | x86_64、aarch64 および中国産 **LoongArch64**（龍芯）アーキテクチャをサポート                                                |
| **macOS**            | [`mac/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/mac/Readme.md)         | Apple Silicon (arm64, NEON) と Intel (x86_64, AVX2) にネイティブ対応し、AVFoundation と Cocoa GUI を統合                    |
| **PlayStation Vita** | [`psvita/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/psvita/Readme.md)   | VitaSDK による携帯ゲーム機向け実験的単眼 SLAM。前後カメラのリアルタイム追跡、ポイントクラウド描画、バイナリマップ保存に対応 |

---

# 🐳 マスコット

<div align="center">

![Mascot](img/mascot-q.png)

_キャラクター：ハッカ_

![Banner](img/note2.svg)

_デモ：「ハッカ島の冒険」_

</div>

---

<br>

# ♥ 貢献者

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)