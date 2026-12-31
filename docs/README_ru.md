![Banner](img/banner_1.svg)
![Banner](img/banner_2.png)

<div align="center">

[简体中文](README_zh.md) · [English](../README.md) · [Русский](README_ru.md) · [한국어](README_ko.md) · [日本語](README_ja.md)

</div>

---

<div align="center">

# 🌿 МятаAR

**Универсальное решение дополненной реальности для мобильных устройств**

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

## 📋 Обзор проекта

**МятаAR (ORB-SLAM2s)** — универсальное решение дополненной реальности (AR) для смартфонов и других мобильных устройств. В его основе лежат визуальное обнаружение и локализация. В принципе, оно может работать на любом устройстве Android с камерой. Основные возможности включают сканирование пространства, обнаружение плоскостей и релокализацию по сохранённым картам.

**Адаптация к условиям**

Как автомобиль переключает передачи в зависимости от условий движения, так и МятаAR автоматически меняет режим отслеживания по ситуации. Когда изображение с камеры ограничено, МятаAR может использовать встроенные датчики для локализации. Датчики в разных телефонах различаются по производителю и точности, поэтому без настройки под конкретное устройство трудно добиться надёжного отслеживания с шестью степенями свободы (**6DoF**). При потере отслеживания по облаку точек система автоматически переходит в более стабильный режим с тремя степенями свободы (**3DoF**).

**Приоритеты проекта**

Приоритет отдан качеству визуализации, стабильности и быстроте отклика AR. Традиционные функции SLAM, включая построение карт и обнаружение замыканий петель, играют меньшую роль.

Проект поддерживает Windows, Linux и macOS, а также несколько наборов инструкций процессора. Основные алгоритмы опираются на ORB-SLAM2, и движок сохраняет его лицензию GPLv3. Подробнее о поддерживаемых платформах и условиях лицензии см. в разделах ниже.

---

## ✨ Основные функции

- **🗺️ Сканирование пространства** —— построение разреженного облака точек в реальном времени с одной камеры
- **💾 Сохранение карты** —— Сохранение карт в локальное хранилище и перезагрузка для будущих сессий
- **🎯 Релокализация и сопоставление** —— Оценка позы и сопоставление признаков при загрузке существующих карт
- **📊 Статистика и управление картами** —— Статистика ключевых кадров / точек карты в реальном времени, список карт с флагами плоскостей и метаданными AR-информации
- **📐 Обнаружение плоскости** —— Интеллектуальное обнаружение пола/поверхности на основе текущей позы
- **🎨 Нативный AR-рендеринг** —— Отрисовка встроенной GLB-модели с помощью **cgltf** и OpenGL ES и её размещение на обнаруженной плоскости
- **🖱️ Управление AR-объектами** —— Размещение, масштабирование (жестом щипка) и взаимодействие с 3D-объектами с сохранением жизненного цикла якорей для нескольких карт
- **📑 Поддержка нескольких карт** —— Одновременная загрузка и сопоставление нескольких файлов карт

---

## 🎬 Проекты сообщества

**Виртуальный AR-питомец на смартфоне (модель VRM)** · [Смотреть видео на Xiaohongshu](https://xhslink.com/o/3alHeebbdmw)

<a href="https://xhslink.com/o/3alHeebbdmw">
  <img src="https://sns-na-i1.xhscdn.com/1040g2sg327sd82bo766g5o0gr8fg8utejmsoclg?imageView2/2/w/1080/format/jpg" alt="Обложка видео о виртуальном AR-питомце" width="280">
</a>

---

## 📱 Протестированные устройства Android

Результаты тестов в таблице приведены для справки.

| SoC                      | Устройство                     | Записанные FPS       |
| ------------------------ | ------------------------------ | -------------------- |
| Snapdragon 8 Elite       | Xiaomi 15                      | 30 FPS               |
| Snapdragon 8 Gen 3       | Redmi K80                      | 30 FPS               |
| Snapdragon 8 Gen 2       | Xiaomi 13 Pro                  | 30 FPS               |
| Snapdragon 8+ Gen 1      | Redmi K60                      | 30 FPS               |
| Snapdragon 870           | Xiaomi 10S                     | 30 FPS               |
| Snapdragon 7s Gen 2      | Redmi Pad Pro                  | 30 FPS               |
| Snapdragon 6s Gen 2      | Redmi Pad 2 SE 4G              | 30 FPS               |
| Snapdragon 765G 5G       | vivo iQOO Z1x                  | 30 FPS               |
| Snapdragon 845           | Google Pixel 3                 | 30 FPS               |
| Snapdragon 835           | Xiaomi 6                       | 30 FPS               |
| Snapdragon AR1 Gen 1     | Rokid Glass3 ENTERPRISE        | 30 FPS               |
| MediaTek Dimensity 6300  | Lenovo Xiaoxin Pad 11          | 30 FPS               |
| UNISOC W527              | Chaodai CD12MAX (смарт-часы)   | 10 FPS (фикс.)       |

---

## 🗺️ Планы на будущее

- [ ] Улучшить скорость картирования и инициализацию
- [ ] Улучшить стабильность AR и надежность 6DoF
- [ ] Оптимизировать конвейер рендеринга для более высоких частот кадров
- [ ] Углубить объединение датчиков (VIO —— визуальная инерциальная одометрия)
- [ ] Прореживание частоты SLAM и адаптивная обработка шума
- [ ] Уточненная логика управления датчиками
- [ ] Обнаружение тёмных / низкокачественных кадров и автоматический пропуск
- [ ] Интеграция с **Unity3D**

---

## 📦 Клонирование репозитория

```
git clone --recursive https://github.com/Olsc/Android_ORB-SLAM2s.git
```

## 💝 Благодарности

- [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2)
- [Исходный порт для Android](https://github.com/Martin20150405/SLAM_AR_Android.git)

---

# 📜 Лицензия

## Основная библиотека ORB-SLAM2

ORB-SLAM2 основная библиотека выпущена под [GPLv3 лицензией](https://github.com/raulmur/ORB_SLAM2/blob/master/LICENSE.txt). Для списка всех зависимостей кода/библиотек (и связанных лицензий) см. [Dependencies.md](https://github.com/raulmur/ORB_SLAM2/blob/master/Dependencies.md).

Для закрытой версии ORB-SLAM2 для коммерческого использования, пожалуйста, свяжитесь с авторами：orbslam (at) unizar (dot) es.

## Этот проект (ORB-SLAM2s)

- **Модуль `app/`**: Лицензирован под **[Apache License 2.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/app/LICENSE)** (Apache-2.0). Интерфейс, предпросмотр камеры и рендеринг GLB.
- **Интерфейс IPC** (`app/src/main/java/com/orb/slam2s/ipc/` и `ISlamService.aidl`): **двойная лицензия Apache-2.0 или GPLv3** (на выбор, см. [LICENSE-DUAL.txt](../app/src/main/java/com/orb/slam2s/ipc/LICENSE-DUAL.txt)). Содержит только протокол AIDL и клиент разделяемой памяти.
- **Движок `MenthaAR/`**: Создан на основе ORB-SLAM2 и распространяется под **[GNU General Public License v3.0](https://github.com/Olsc/Android_ORB-SLAM2s/blob/main/MenthaAR/LICENSE)** (GPLv3). Содержит алгоритмы C++ SLAM, датчики и объединение поз.
- **Изоляция процессов**: `app` и движок `MenthaAR` работают в разных процессах (в версии со службой — в разных APK) и обмениваются данными только через Binder IPC и разделяемую память (Ashmem/memfd).

### Три вида пакетов

| Пакет                               | Модуль              | applicationId    | Лицензия                        | Описание                                                                       |
| ----------------------------------- | ------------------- | ---------------- | ------------------------------- | ------------------------------------------------------------------------------ |
| **app** (полная версия)             | `:app`              | `com.orb.slam2s` | Условия GPLv3 (содержит движок) | Всё в одном APK, другие APK не нужны                                           |
| **MenthaAR-Service** (пакет службы) | `:MenthaAR-Service` | `com.mentha.ar`  | GPLv3                           | Служба без значка запуска. Для привязки требуется разрешение уровня signature. |
| **app со службой** (app-lite)       | `:app-lite`         | `com.orb.slam2s` | Apache-2.0                      | Клиент для MenthaAR-Service.                                                   |

Полная версия и версия со службой имеют одинаковый `applicationId`, поэтому их нельзя установить одновременно. Команда сборки: `./gradlew :app:assembleRelease :MenthaAR-Service:assembleRelease :app-lite:assembleLiteRelease`.

### Установка версии со службой

1. Сначала установите пакет службы `MenthaAR-Service`, затем версию app со службой (подпись должна совпадать).
2. На телефонах с фирменным управлением автозапуском система может блокировать службу, которая ни разу не запускалась. Тогда приложение покажет подсказку и откроет нужную страницу настроек: разрешите автозапуск для **MenthaAR-Service** и вернитесь в приложение.

### Распространение App

При распространении `app` или `MenthaAR-Service` предоставьте соответствующий исходный код движка `MenthaAR` (или письменное предложение о его предоставлении), приложите полный текст GPLv3 и отметьте внесённые изменения. Сохраните сведения об авторских правах и NOTICE для файлов Apache-2.0 в `app/` и соблюдайте запрет на дополнительные ограничения для движка.

> Это краткое изложение, а не юридическая консультация. Перед коммерческим распространением проконсультируйтесь с юристом.

Подробности см. в файлах [LICENSE](../LICENSE), [app/LICENSE](../app/LICENSE) и [MenthaAR/LICENSE](../MenthaAR/LICENSE).

Для сотрудничества по проекту или других вопросов обращайтесь：**OlscStudio@outlook.com**

## Сторонние зависимости и лицензии

- **[OpenCV](https://github.com/opencv/opencv)** —— **Apache 2.0 License**. Движок больше не линкуется с OpenCV; часть алгоритмов в `mcv/` (Jacobi SVD, билинейное масштабирование, структура FAST, схема PnP RANSAC) следует его реализации под Apache-2.0.
- **[cgltf](https://github.com/jkuhlmann/cgltf)** —— **MIT License**. Однофайловый C-парсер glTF 2.0 / GLB для быстрой нативной загрузки 3D-моделей в модуле app.
- **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** —— **BSD 3-Clause License**. Используется для быстрого и масштабируемого сопоставления изображений.
- **[g2o](https://github.com/RainerKuemmerle/g2o)** —— **BSD License** (основные компоненты). Используется для нелинейной оптимизации.
- **[Eigen3](http://eigen.tuxfamily.org/)** —— **MPL2 (Mozilla Public License v2.0)**. Используется для матричных операций и алгебраических вычислений.

### mcv

Матрицы, ключевые точки, масштабирование/расширение границ/перевод в градации серого, FAST-9, SVD/разложение по собственным значениям, EPnP + RANSAC и Rodrigues реализованы в `MenthaAR/src/main/cpp/mcv/` (чистый C++11, без специфичных для CPU инструкций) и общие для Android, Linux, Windows, macOS и PS Vita.

### 📝 Академические цитаты

**[Монокамера]** Raúl Mur-Artal, J. M. M. Montiel and Juan D. Tardós. **ORB-SLAM: A Versatile and Accurate Monocular SLAM System**. _IEEE Transactions on Robotics,_ vol. 31, no. 5, pp. 1147–1163, 2015. (**2015 IEEE Transactions on Robotics Best Paper Award**). **[PDF](http://webdiis.unizar.es/~raulmur/MurMontielTardosTRO15.pdf)**

**[Стерео и RGB-D]** Raúl Mur-Artal and Juan D. Tardós. **ORB-SLAM2: an Open-Source SLAM System for Monocular, Stereo and RGB-D Cameras**. _IEEE Transactions on Robotics,_ vol. 33, no. 5, pp. 1255–1262, 2017. **[PDF](https://128.84.21.199/pdf/1610.06475.pdf)**

**[DBoW2 Place Recognizer]** Dorian Gálvez-López and Juan D. Tardós. **Bags of Binary Words for Fast Place Recognition in Image Sequences**. _IEEE Transactions on Robotics,_ vol. 28, no. 5, pp. 1188–1197, 2012. **[PDF](http://doriangalvez.com/php/dl.php?dlp=GalvezTRO12.pdf)**

<details>
<summary>Записи BibTeX</summary>

Если вы используете ORB-SLAM2 (монокамеру) в академической работе, пожалуйста, цитируйте：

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

Если вы используете ORB-SLAM2 (стерео или RGB-D) в академической работе, пожалуйста, цитируйте：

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

Если вы используете эту Android-адаптацию (ORB-SLAM2s) в академической работе, пожалуйста, укажите этот открытый исходный URL проекта.

---

# 💻 Кроссплатформенная поддержка (Desktop & Embedded)

Помимо Android, в каталоге `MenthaAR/src/main/cpp/Thirdparty_Platforms/` представлены автономные реализации SLAM и инструменты офлайн-тестирования для настольных ПК и портативных консолей, использующие единый алгоритмический стек SLAM:

| Платформа            | Каталог                                                                       | Описание                                                                                                                                                |
| :------------------- | :---------------------------------------------------------------------------- | :------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **Windows**          | [`windows/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/windows/Readme.md) | Поддержка MSVC/MinGW, ускорение AVX2 SIMD, SLAM в реальном времени с веб-камеры и видео-бенчмарки                                                       |
| **Ubuntu / Linux**   | [`ubuntu/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/ubuntu/Readme.md)   | Поддержка архитектур x86_64, aarch64 и китайской **LoongArch64**                                                                                        |
| **macOS**            | [`mac/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/mac/Readme.md)         | Нативная поддержка Apple Silicon (arm64, NEON) и Intel (x86_64, AVX2) с AVFoundation и Cocoa GUI                                                        |
| **PlayStation Vita** | [`psvita/`](../MenthaAR/src/main/cpp/Thirdparty_Platforms/psvita/Readme.md)   | Экспериментальный монокулярный SLAM на базе VitaSDK для консоли, поддержка передней/задней камер, рендеринг точечных облаков и сохранение бинарных карт |

---

# 🐳 Талисман

<div align="center">

![Mascot](img/mascot-q.png)

_Персонаж: Мята_

![Banner](img/note2.svg)

_Демонстрация: «Приключения на Мятном острове»_

</div>

---

<br>

# ♥ Участники

[![Contributors](https://contrib.rocks/image?repo=Olsc/Android_ORB-SLAM2s)](https://github.com/Olsc/Android_ORB-SLAM2s/graphs/contributors)