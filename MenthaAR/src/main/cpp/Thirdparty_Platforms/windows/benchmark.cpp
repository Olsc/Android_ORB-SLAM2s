/**
 * Copyright (C) 2025-2026 Olsc <OlscStudio@outlook.com>
 *
 * This file is part of the Android ORB-SLAM2s project (a fork of ORB-SLAM2).
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

// MenthaAR SLAM Benchmark：离线视频性能与稳定性评测工具
// 用法: ./MenthaAR_Benchmark <video_path> [output_report_prefix] [--loops N]

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <chrono>
#include <mutex>
#include <thread>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <map>
#include <csignal>
#include <cstdio>   // popen, pclose, fgets
#include <cstdlib>  // std::system
#include <cstring>  // std::memcpy
#ifdef _WIN32
#include <windows.h>
#include <psapi.h>
#pragma comment(lib, "psapi.lib") // GetProcessMemoryInfo
#else
#include <unistd.h> // sysconf, getpagesize
#endif
#include <opencv2/opencv.hpp>
#include "mcv/mcv.h"

#include "include/System.h"
#include "Common.h"
#include "UIUtils.h"
#include "Matrix.h"
#include "include/Config.h"

// 全局状态变量
ORB_SLAM2::System* slamSys = nullptr;

float fx, fy, cx, cy;
double timeStamp = 0.0;
bool gEnablePointCloudDisplay = true;
bool gShowMemoryPanel = true; // 是否开启内存分布可视化仪表盘

std::mutex gSlamStateMutex;
std::mutex gMapDataMutex;

std::vector<ORB_SLAM2::MapPoint*> vMPs;
std::vector<mcv::KeyPoint> vKeys;
mcv::Mat Tcw;

// 循环控制与评测状态
int gTargetLoops = 1;
int gCurrentLoop = 1;
bool gBenchmarkCompleted = false;
bool gBenchmarkPaused = false;
std::string gVideoPath = "";
std::string gOutputPrefix = "benchmark_report";
// 性能与显示模式由程序自动判定，不暴露命令行开关。
// gMaxSpeed 控制 30FPS 节流，gNoGui 控制是否显示窗口，当前均关闭。
constexpr bool gMaxSpeed = false;
constexpr bool gNoGui    = false;

// 信号处理：Ctrl+C 提前结束并输出报告
volatile bool gStopRequested = false;
void signalHandler(int) { gStopRequested = true; }

// 数据结构定义
struct FrameRecord {
    int loopId;
    int frameId;
    double timestamp;
    int trackingState;
    double processMs;
    int trackedPoints;
    int keypoints;
    int isKeyframe;
    int totalMapPoints;
    int totalKeyframes;
    double rssMB;
};

struct MemoryInfo {
    double vmsMB = 0.0;
    double rssMB = 0.0;
    double peakRssMB = 0.0;
    double mpMemMB = 0.0;
    double kfMemMB = 0.0;
    double bufferMemMB = 0.0;
    double otherMemMB = 0.0;
};

struct ScoreCard {
    double overallScore = 0.0;
    std::string grade = "D";
    double trackingScore = 0.0;  // 权重 0.4
    double latencyScore = 0.0;   // 权重 0.3
    double stabilityScore = 0.0; // 权重 0.2
    double memoryScore = 0.0;    // 权重 0.1
    int totalFrames = 0;
    int okFrames = 0;
    int lostFrames = 0;
    double okRatio = 0.0;
    double meanMs = 0.0;
    double medianMs = 0.0;
    double p95Ms = 0.0;
    double p99Ms = 0.0;
    int maxContinuousOk = 0;
    double peakRssMB = 0.0;
    double endRssMB = 0.0;
    int finalMPs = 0;
    int finalKFs = 0;
};

std::vector<FrameRecord> gRecords;
std::vector<double> gRssHistory;
ScoreCard gScoreCard;

// GUI 菜单项结构体
struct Button {
    std::string label;
    cv::Rect rect;
    cv::Scalar color;
    bool isHovered;
    std::function<void()> action;
};

struct MenuSection {
    std::string title;
    cv::Rect rect;
    bool expanded;
    std::vector<Button> buttons;
};

std::vector<MenuSection> menuSections;
cv::Point mousePos(-1, -1);

static const int kDrawerWidth = 240;
static const int kDrawerHotZone = 10;
static bool gDrawerVisible = false;
static int gFrameWidth = 0;

// 前置函数声明
void initMenu();
void drawGUI(cv::Mat& frame, int trackingState, int fps, const MemoryInfo& memInfo, int curLoop, int totalLoops);
void drawMemoryDashboard(cv::Mat& frame, const MemoryInfo& memInfo, const std::vector<double>& rssHist);
void drawScoreCardModal(cv::Mat& frame, const ScoreCard& card);
void onMouse(int event, int x, int y, int flags, void* userdata);
void drawTrackedPoints(const std::vector<mcv::KeyPoint>& vKeys, const std::vector<ORB_SLAM2::MapPoint*>& vMPs,
                       cv::Mat& im, float cx = 0.0f, float cy = 0.0f);
void drawAllMapPoints(const mcv::Mat& Tcw, const std::vector<ORB_SLAM2::MapPoint*>& allMapPoints,
                      cv::Mat& im, float fx, float fy, float cx, float cy, bool drawOnlyLoaded = true);
MemoryInfo getMemoryInfo(int numMPs, int numKFs);
ScoreCard calculateScoreCard(const std::vector<FrameRecord>& records, int totalFrames);
void resetBenchmarkState();

// 视频格式兼容工具 (多流 AVI 处理)
static std::string tryStripAudioStream(const std::string& path) {
    size_t dot = path.find_last_of('.');
    if (dot == std::string::npos) return "";
    std::string ext = path.substr(dot);
    if (ext != ".avi" && ext != ".AVI") return "";

#ifdef _WIN32
    // Windows: 使用 _popen/_pclose 与 where 命令探测 ffmpeg
    FILE* which = _popen("where ffmpeg 2>NUL", "r");
#else
    FILE* which = popen("which ffmpeg 2>/dev/null", "r");
#endif
    if (!which) return "";
    char check[16] = {};
    bool hasFfmpeg = (fgets(check, sizeof(check), which) != nullptr);
#ifdef _WIN32
    _pclose(which);
#else
    pclose(which);
#endif
    if (!hasFfmpeg) return "";

    std::string fixed = path + ".noaudio.avi";
#ifdef _WIN32
    const char* devNullRedirect = "2>NUL";
#else
    const char* devNullRedirect = "2>/dev/null";
#endif
    std::string cmd = "ffmpeg -y -i \"" + path + "\" -vcodec copy -an \"" + fixed + "\" " + devNullRedirect;
    if (std::system(cmd.c_str()) == 0) {
        std::cout << "[INFO] 检测到多流 AVI，已自动剥离音频流: " << fixed << "\n";
        return fixed;
    }
    return "";
}

// ffmpeg 快速解码：检测到 ffmpeg 时按视频原始分辨率逐帧流式读取，避免 OpenCV 的解码瓶颈。
#ifdef _WIN32
#  define BENCH_POPEN  _popen
#  define BENCH_PCLOSE _pclose
#else
#  define BENCH_POPEN  popen
#  define BENCH_PCLOSE pclose
#endif

static bool probeFfmpeg() {
#ifdef _WIN32
    FILE* which = BENCH_POPEN("where ffmpeg 2>NUL", "r");
#else
    FILE* which = BENCH_POPEN("which ffmpeg 2>/dev/null", "r");
#endif
    if (!which) return false;
    char buf[16] = {};
    bool ok = (fgets(buf, sizeof(buf), which) != nullptr);
    BENCH_PCLOSE(which);
    return ok;
}

// ffmpeg 视频流读取器：按视频原始分辨率解码 BGR，经管道逐帧读取，不缓存整段视频。
struct FFmpegVideoReader {
    FILE* pipe = nullptr;
    int width = 0;
    int height = 0;
    std::vector<uchar> buf;

    ~FFmpegVideoReader() { close(); }

    bool open(const std::string& path, int w, int h) {
        close();
        if (w <= 0 || h <= 0) return false;
        width = w;
        height = h;
        buf.resize((size_t)w * (size_t)h * 3u);
        std::string cmd = "ffmpeg -v error -i \"" + path +
                          "\" -pix_fmt bgr24 -f rawvideo -";
#ifdef _WIN32
        cmd += " 2>NUL";
#else
        cmd += " 2>/dev/null";
#endif
        pipe = BENCH_POPEN(cmd.c_str(), "rb");
        return pipe != nullptr;
    }

    // 读取下一帧，返回 false 表示结束；out 引用内部缓冲，下次 read 前有效。
    bool read(cv::Mat& out) {
        if (!pipe) return false;
        const size_t frameBytes = buf.size();
        size_t off = 0;
        while (off < frameBytes) {
            size_t got = fread(buf.data() + off, 1, frameBytes - off, pipe);
            if (got == 0) break;
            off += got;
        }
        if (off < frameBytes) {
            out.release();
            return false;
        }
        out = cv::Mat(height, width, CV_8UC3, buf.data());
        return true;
    }

    void close() {
        if (pipe) {
            BENCH_PCLOSE(pipe);
            pipe = nullptr;
        }
    }
};

// 运行 ffprobe 并返回全部标准输出
static bool runFfprobe(const std::string& args, std::string& out) {
    std::string cmd = "ffprobe -v error " + args;
#ifdef _WIN32
    cmd += " 2>NUL";
#else
    cmd += " 2>/dev/null";
#endif
    FILE* p = BENCH_POPEN(cmd.c_str(), "r");
    if (!p) return false;
    char line[256] = {};
    out.clear();
    while (fgets(line, sizeof(line), p)) out += line;
    BENCH_PCLOSE(p);
    return !out.empty();
}

// 查询视频显示分辨率（含 rotation 元数据）；兼容旧版 stream_tags 与新版 stream_side_data。
static bool probeVideoSize(const std::string& path, int& w, int& h) {
    const std::string q = "\"" + path + "\"";
    std::string out;
    if (!runFfprobe("-select_streams v:0 -show_entries stream=width,height "
                    "-of default=noprint_wrappers=1 " + q, out))
        return false;
    int pw = 0, ph = 0;
    if (sscanf(out.c_str(), "width=%d", &pw) != 1) return false;
    const char* hp = std::strstr(out.c_str(), "height=");
    if (!hp || sscanf(hp, "height=%d", &ph) != 1) return false;
    if (pw <= 0 || ph <= 0) return false;
    int rot = 0;
    if (runFfprobe("-select_streams v:0 -show_entries stream_tags=rotate "
                   "-of default=noprint_wrappers=1:nokey=1 " + q, out))
        sscanf(out.c_str(), "%d", &rot);
    if (rot == 0 && runFfprobe("-select_streams v:0 -show_entries stream_side_data=rotation "
                               "-of default=noprint_wrappers=1:nokey=1 " + q, out))
        sscanf(out.c_str(), "%d", &rot);
    if (rot == 90 || rot == -90 || rot == 270 || rot == -270)
        std::swap(pw, ph);
    w = pw;
    h = ph;
    return true;
}

// 跨平台进程内存读取与估计函数
MemoryInfo getMemoryInfo(int numMPs, int numKFs) {
    MemoryInfo info;
#ifdef _WIN32
    // Windows: 通过 PSAPI 读取进程内存（工作集≈RSS，私有提交字节≈VMS）
    PROCESS_MEMORY_COUNTERS_EX pmc = {};
    pmc.cb = sizeof(pmc);
    if (GetProcessMemoryInfo(GetCurrentProcess(),
                             reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pmc), sizeof(pmc))) {
        info.rssMB = pmc.WorkingSetSize / (1024.0 * 1024.0);
        info.vmsMB = pmc.PrivateUsage / (1024.0 * 1024.0);
        info.peakRssMB = pmc.PeakWorkingSetSize / (1024.0 * 1024.0);
    }
#else
    long pageSizeBytes = sysconf(_SC_PAGESIZE);
    if (pageSizeBytes <= 0) pageSizeBytes = 4096;

    std::ifstream statm("/proc/self/statm");
    if (statm.is_open()) {
        long pagesTotal = 0, pagesResident = 0;
        statm >> pagesTotal >> pagesResident;
        info.vmsMB = (pagesTotal * pageSizeBytes) / (1024.0 * 1024.0);
        info.rssMB = (pagesResident * pageSizeBytes) / (1024.0 * 1024.0);
        statm.close();
    }

    std::ifstream status("/proc/self/status");
    if (status.is_open()) {
        std::string line;
        while (std::getline(status, line)) {
            if (line.find("VmPeak:") == 0) {
                long val = 0;
                sscanf(line.c_str(), "VmPeak:\t%ld kB", &val);
                info.peakRssMB = val / 1024.0;
                break;
            }
        }
        status.close();
    }
#endif
    if (info.peakRssMB <= 0) info.peakRssMB = info.rssMB;

    // 估计结构内存开销
    info.mpMemMB = (numMPs * 450.0) / (1024.0 * 1024.0);
    info.kfMemMB = (numKFs * 55.0 * 1024.0) / (1024.0 * 1024.0);
    info.bufferMemMB = (1280 * 720 * 3 * 2 + 640 * 360 * 2) / (1024.0 * 1024.0); // 约 7 MB
    info.otherMemMB = std::max(0.0, info.rssMB - (info.mpMemMB + info.kfMemMB + info.bufferMemMB));

    return info;
}

// 综合性能评分计算逻辑
ScoreCard calculateScoreCard(const std::vector<FrameRecord>& records, int totalFrames) {
    ScoreCard card;
    card.totalFrames = totalFrames;
    if (records.empty() || totalFrames <= 0) return card;

    for (const auto& r : records) {
        if (r.trackingState == ORB_SLAM2::Tracking::OK) card.okFrames++;
        else if (r.trackingState == ORB_SLAM2::Tracking::LOST) card.lostFrames++;
    }
    card.okRatio = (double)card.okFrames / totalFrames * 100.0;

    std::vector<double> times;
    times.reserve(records.size());
    for (const auto& r : records) times.push_back(r.processMs);
    std::sort(times.begin(), times.end());

    auto pct = [&](double p) -> double {
        if (times.empty()) return 0.0;
        size_t idx = std::min(times.size() - 1, (size_t)(times.size() * p / 100.0));
        return times[idx];
    };

    card.meanMs = std::accumulate(times.begin(), times.end(), 0.0) / times.size();
    card.medianMs = pct(50);
    card.p95Ms = pct(95);
    card.p99Ms = pct(99);

    // 最长连续 OK 段
    int curOk = 0, maxOk = 0;
    for (const auto& r : records) {
        if (r.trackingState == ORB_SLAM2::Tracking::OK) {
            curOk++;
            if (curOk > maxOk) maxOk = curOk;
        } else {
            curOk = 0;
        }
    }
    card.maxContinuousOk = maxOk;

    card.finalMPs = records.back().totalMapPoints;
    card.finalKFs = records.back().totalKeyframes;
    card.endRssMB = records.back().rssMB;

    double peak = 0.0;
    for (const auto& r : records) if (r.rssMB > peak) peak = r.rssMB;
    card.peakRssMB = peak;

    // 1. 跟踪得分（权重 0.4）
    card.trackingScore = card.okRatio;

    // 2. 实时性延迟得分（权重 0.3）
    const double targetMs = 33.33;
    if (card.meanMs <= targetMs) {
        card.latencyScore = 100.0;
    } else {
        card.latencyScore = std::max(0.0, 100.0 - (card.meanMs - targetMs) * 2.5);
    }

    // 3. 地图稳定性得分（权重 0.2）
    double contRatio = (double)maxOk / totalFrames;
    double density = (double)card.finalMPs / (card.finalKFs + 1);
    double densityScore = std::min(100.0, density * 0.2 * 100.0);
    card.stabilityScore = std::min(100.0, 0.6 * (contRatio * 100.0) + 0.4 * densityScore);

    // 4. 内存健康度得分（权重 0.1）
    card.memoryScore = std::max(0.0, 100.0 - std::min(50.0, card.peakRssMB / 10.0));

    // 综合加权总分
    card.overallScore = 0.40 * card.trackingScore +
                        0.30 * card.latencyScore +
                        0.20 * card.stabilityScore +
                        0.10 * card.memoryScore;

    // 评级
    if (card.overallScore >= 95.0) card.grade = "S+";
    else if (card.overallScore >= 90.0) card.grade = "S";
    else if (card.overallScore >= 80.0) card.grade = "A";
    else if (card.overallScore >= 70.0) card.grade = "B";
    else if (card.overallScore >= 60.0) card.grade = "C";
    else card.grade = "D";

    return card;
}

// JSON / CSV 导出报告
void exportReports(const std::string& prefix, const ScoreCard& card, const std::vector<FrameRecord>& records) {
    // JSON 报告
    std::string jsonPath = prefix + ".json";
    std::ofstream ofs(jsonPath);
    if (ofs.is_open()) {
        ofs << "{\n";
        ofs << "  \"score_card\": {\n";
        ofs << "    \"overall_score\": " << std::fixed << std::setprecision(1) << card.overallScore << ",\n";
        ofs << "    \"grade\": \"" << card.grade << "\",\n";
        ofs << "    \"tracking_score\": " << card.trackingScore << ",\n";
        ofs << "    \"latency_score\": " << card.latencyScore << ",\n";
        ofs << "    \"stability_score\": " << card.stabilityScore << ",\n";
        ofs << "    \"memory_score\": " << card.memoryScore << "\n";
        ofs << "  },\n";
        ofs << "  \"summary\": {\n";
        ofs << "    \"total_loops\": " << gTargetLoops << ",\n";
        ofs << "    \"total_frames\": " << card.totalFrames << ",\n";
        ofs << "    \"ok_frames\": " << card.okFrames << ",\n";
        ofs << "    \"lost_frames\": " << card.lostFrames << ",\n";
        ofs << "    \"ok_ratio\": " << card.okRatio << ",\n";
        ofs << "    \"max_continuous_ok\": " << card.maxContinuousOk << ",\n";
        ofs << "    \"final_map_points\": " << card.finalMPs << ",\n";
        ofs << "    \"final_keyframes\": " << card.finalKFs << "\n";
        ofs << "  },\n";
        ofs << "  \"timing\": {\n";
        ofs << "    \"mean_ms\": " << card.meanMs << ",\n";
        ofs << "    \"median_ms\": " << card.medianMs << ",\n";
        ofs << "    \"p95_ms\": " << card.p95Ms << ",\n";
        ofs << "    \"p99_ms\": " << card.p99Ms << "\n";
        ofs << "  },\n";
        ofs << "  \"memory\": {\n";
        ofs << "    \"peak_rss_mb\": " << card.peakRssMB << ",\n";
        ofs << "    \"end_rss_mb\": " << card.endRssMB << "\n";
        ofs << "  },\n";
        ofs << "  \"records\": [\n";
        for (size_t i = 0; i < records.size(); ++i) {
            const auto& r = records[i];
            ofs << "    {\"loop\":" << r.loopId
                << ",\"frame\":" << r.frameId
                << ",\"ts\":" << r.timestamp
                << ",\"state\":" << r.trackingState
                << ",\"ms\":" << r.processMs
                << ",\"tracked\":" << r.trackedPoints
                << ",\"total_mp\":" << r.totalMapPoints
                << ",\"total_kf\":" << r.totalKeyframes
                << ",\"rss_mb\":" << r.rssMB << "}";
            if (i < records.size() - 1) ofs << ",";
            ofs << "\n";
        }
        ofs << "  ]\n";
        ofs << "}\n";
        ofs.close();
    }

    // CSV 报告
    std::string csvPath = prefix + ".csv";
    std::ofstream cfs(csvPath);
    if (cfs.is_open()) {
        cfs << "loop_id,frame_id,timestamp,tracking_state,process_ms,tracked_points,total_map_points,total_keyframes,rss_mb\n";
        for (const auto& r : records) {
            cfs << r.loopId << "," << r.frameId << "," << r.timestamp << "," << r.trackingState << ","
                << r.processMs << "," << r.trackedPoints << "," << r.totalMapPoints << ","
                << r.totalKeyframes << "," << r.rssMB << "\n";
        }
        cfs.close();
    }

    std::cout << "[Benchmark] Report files exported: " << jsonPath << " / " << csvPath << std::endl;
}

// 终端摘要打印
void printTerminalReport(const ScoreCard& card) {
    std::cout << "\n==========================================================\n";
    std::cout << "          MenthaAR Benchmark Final Scorecard\n";
    std::cout << "==========================================================\n";
    std::cout << "  Overall Score:  " << std::fixed << std::setprecision(1) << card.overallScore << " / 100  [" << card.grade << "]\n";
    std::cout << "  --------------------------------------------------------\n";
    std::cout << "  Tracking Quality Score (40%):  " << card.trackingScore << "  (OK: " << card.okRatio << "%)\n";
    std::cout << "  Real-time Latency Score (30%): " << card.latencyScore << "  (Mean: " << card.meanMs << " ms)\n";
    std::cout << "  Map Stability Score     (20%): " << card.stabilityScore << "  (Cont OK: " << card.maxContinuousOk << " frames)\n";
    std::cout << "  Memory Health Score     (10%): " << card.memoryScore << "  (Peak RSS: " << card.peakRssMB << " MB)\n";
    std::cout << "  --------------------------------------------------------\n";
    std::cout << "  Total Loops: " << gTargetLoops << " | Total Processed: " << card.totalFrames << " frames\n";
    std::cout << "  Final Map Points: " << card.finalMPs << " | Final Keyframes: " << card.finalKFs << "\n";
    std::cout << "==========================================================\n\n";
}

void resetBenchmarkState() {
    {
        std::lock_guard<std::mutex> lockData(gMapDataMutex);
        vMPs.clear();
        vKeys.clear();
    }
    gRecords.clear();
    gRssHistory.clear();
    gCurrentLoop = 1;
    gBenchmarkCompleted = false;
    gBenchmarkPaused = false;
    timeStamp = 0.0;
    if (slamSys) {
        slamSys->Reset(false);
    }
    std::cout << "[Benchmark] State reset successfully." << std::endl;
}

// 主函数
int main(int argc, char** argv) {
    std::cout << "==========================================================" << std::endl;
    std::cout << "   MenthaAR SLAM Benchmark & Memory Profiler" << std::endl;
    std::cout << "==========================================================" << std::endl;

    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <video_path> [output_prefix] [--loops N]\n";
        return 1;
    }

    gVideoPath = argv[1];
    for (int i = 2; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--loops" || arg == "-n") {
            if (i + 1 < argc) {
                gTargetLoops = std::max(1, std::stoi(argv[++i]));
            }
        } else if (arg.find("--loops=") == 0) {
            gTargetLoops = std::max(1, std::stoi(arg.substr(8)));
        } else if (arg[0] != '-') {
            gOutputPrefix = arg;
        }
    }

    signal(SIGINT, signalHandler);

    fx = ORB_SLAM2::CAMERA_FX;
    fy = ORB_SLAM2::CAMERA_FY;
    cx = ORB_SLAM2::CAMERA_CX;
    cy = ORB_SLAM2::CAMERA_CY;

    std::cout << "[Benchmark] Loading vocabulary & initializing SLAM..." << std::endl;
    slamSys = new ORB_SLAM2::System("", ORB_SLAM2::System::MONOCULAR);
    // 共享引擎将 OpenCV 并行线程限制为 2，此处按逻辑核心数覆盖，仅作用于本可执行文件。
    cv::setNumThreads(cv::getNumberOfCPUs());
    std::cout << "[Benchmark] OpenCV parallel threads = " << cv::getNumThreads() << std::endl;
    std::cout << "[Benchmark] SLAM engine initialized!" << std::endl;

    cv::VideoCapture cap(gVideoPath);
    if (!cap.isOpened()) {
        std::string fixed = tryStripAudioStream(gVideoPath);
        if (!fixed.empty()) {
            cap.open(fixed);
            if (cap.isOpened()) gVideoPath = fixed;
        }
        if (!cap.isOpened()) {
            std::cerr << "[ERROR] Cannot open video source: " << gVideoPath << std::endl;
            delete slamSys;
            return -1;
        }
    }

    double inputFps = cap.get(cv::CAP_PROP_FPS);
    if (inputFps <= 0) inputFps = ORB_SLAM2::SYSTEM_FPS;
    const double TARGET_FPS = ORB_SLAM2::SYSTEM_FPS;
    int totalInputFrames = (int)cap.get(cv::CAP_PROP_FRAME_COUNT);

    std::cout << "[Benchmark] Video: " << gVideoPath << " (" << totalInputFrames << " frames @ " << inputFps << " FPS)\n";
    std::cout << "[Benchmark] Processing Target: " << (gMaxSpeed ? std::string("MAX SPEED (no throttle)") : (std::string("Fixed ") + std::to_string((int)TARGET_FPS) + " FPS")) << ", Loops: " << gTargetLoops << "\n";

    cap.set(cv::CAP_PROP_FRAME_WIDTH, ORB_SLAM2::UBUNTU_CAPTURE_WIDTH);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, ORB_SLAM2::UBUNTU_CAPTURE_HEIGHT);

    if (!gNoGui) {
        cv::namedWindow("MenthaAR SLAM Benchmark Engine", cv::WINDOW_AUTOSIZE);
        initMenu();
        cv::setMouseCallback("MenthaAR SLAM Benchmark Engine", onMouse, nullptr);
    }

    cv::Mat frame, imgGr, imgRgba;
    int fps = 0;
    int status = 0;
    auto lastTime = std::chrono::steady_clock::now();
    int frameCounter = 0;
    int globalFrameId = 0;

    auto lastProcessTime = std::chrono::steady_clock::now();
    // 输入帧率高于目标时才跳帧，否则逐帧处理，避免快解码时漏送 SLAM。
    const bool needFrameSkip = (inputFps > TARGET_FPS + 0.5);
    const double processInterval = (gMaxSpeed || !needFrameSkip) ? 0.0 : 1.0 / TARGET_FPS;

    double playBaseMsec = -1.0;
    double playBaseWallMs = 0.0;
    long frameIdx = 0;
    auto nowWallMs = []() -> double {
        return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    };

    // ffmpeg 以视频原始分辨率快速解码；逐帧流式读取，显示端与 SLAM 端各自缩放。
    FFmpegVideoReader ffmpegReader;
    bool useFfmpegFrames = false;
    int ffmpegNativeW = 0;
    int ffmpegNativeH = 0;
    if (probeFfmpeg()) {
        int pw = 0, ph = 0;
        if (probeVideoSize(gVideoPath, pw, ph)) {
            ffmpegNativeW = pw;
            ffmpegNativeH = ph;
        } else {
            ffmpegNativeW = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
            ffmpegNativeH = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
        }
        if (ffmpegNativeW > 0 && ffmpegNativeH > 0 &&
            ffmpegReader.open(gVideoPath, ffmpegNativeW, ffmpegNativeH)) {
            useFfmpegFrames = true;
            std::cout << "[Benchmark] ffmpeg fast decoder @ native " << ffmpegNativeW
                      << "x" << ffmpegNativeH << " (streaming, low memory)" << std::endl;
        } else {
            std::cout << "[WARN] ffmpeg fast path failed, falling back to OpenCV VideoCapture (slower decode)" << std::endl;
        }
    } else {
        std::cout << "[WARN] 未检测到 ffmpeg 环境，将使用 OpenCV VideoCapture 解码（速度较慢；建议安装 ffmpeg 并加入 PATH）" << std::endl;
    }

    gRecords.reserve(totalInputFrames > 0 ? totalInputFrames * gTargetLoops : ORB_SLAM2::BENCH_RESERVE_DEFAULT);

    // 帧读取：优先 ffmpeg 流式原始分辨率，否则回退 OpenCV VideoCapture。
    auto readFrame = [&](cv::Mat& out) -> bool {
        if (useFfmpegFrames) return ffmpegReader.read(out);
        cap >> out;
        return !out.empty();
    };
    auto rewindVideo = [&]() {
        if (useFfmpegFrames) ffmpegReader.open(gVideoPath, ffmpegNativeW, ffmpegNativeH);
        else cap.set(cv::CAP_PROP_POS_FRAMES, 0);
    };

    while (!gStopRequested) {
        if (!gBenchmarkCompleted && !gBenchmarkPaused) {
            if (!readFrame(frame)) {
                if (gCurrentLoop < gTargetLoops) {
                    gCurrentLoop++;
                    rewindVideo();
                    readFrame(frame);
                    frameIdx = 0;
                    playBaseMsec = -1.0;
                    std::cout << "\n[Benchmark] Advanced to Loop " << gCurrentLoop << " / " << gTargetLoops << std::endl;
                } else {
                    gBenchmarkCompleted = true;
                    gScoreCard = calculateScoreCard(gRecords, globalFrameId);
                    printTerminalReport(gScoreCard);
                    exportReports(gOutputPrefix, gScoreCard, gRecords);
                    if (gNoGui) gStopRequested = true;  // 无头模式：报告输出后直接结束
                }
            }
        }

        // 墙钟播放同步（按视频时间戳实时节奏播放）
        char key = -1;
        if (!frame.empty() && !gBenchmarkCompleted && !gBenchmarkPaused) {
            frameIdx++;
            if (!gMaxSpeed) {
                double curMsec = useFfmpegFrames ? ((frameIdx - 1) * 1000.0 / inputFps)
                                                 : cap.get(cv::CAP_PROP_POS_MSEC);
                if (curMsec < 0) curMsec = (frameIdx - 1) * 1000.0 / inputFps;
                if (playBaseMsec < 0 || curMsec < playBaseMsec - 500.0) {
                    playBaseMsec = curMsec;
                    playBaseWallMs = nowWallMs();
                }
                double videoElapsed = curMsec - playBaseMsec;
                double wallElapsed = nowWallMs() - playBaseWallMs;
                if (videoElapsed > wallElapsed + 3.0) {
                    double need = videoElapsed - wallElapsed;
                    double waited = 0.0;
                    while (waited < need) {
                        double step = std::min(need - waited, 5.0);
                        std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(step));
                        waited += step;
                        if (!gNoGui) {
                            char k = (char)cv::waitKey(1);
                            if (k == 27 || k == 'q') { key = k; break; }
                        }
                    }
                } else if (wallElapsed - videoElapsed > 250.0) {
                    playBaseMsec = curMsec;
                    playBaseWallMs = nowWallMs();
                }
            }
        }
        if (key == 27 || key == 'q') break;

        // 计算 GUI 渲染 FPS
        frameCounter++;
        auto currentTime = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::seconds>(currentTime - lastTime).count();
        if (duration >= 1.0) {
            fps = frameCounter;
            frameCounter = 0;
            lastTime = currentTime;
        }

        if (!gNoGui) {
            if (!frame.empty()) {
                const int MAX_DISPLAY_W = ORB_SLAM2::UBUNTU_MAX_DISPLAY_W;
                const int MAX_DISPLAY_H = ORB_SLAM2::UBUNTU_MAX_DISPLAY_H;
                if (frame.cols > MAX_DISPLAY_W || frame.rows > MAX_DISPLAY_H) {
                    float scale = std::min((float)MAX_DISPLAY_W / frame.cols,
                                           (float)MAX_DISPLAY_H / frame.rows);
                    cv::resize(frame, imgRgba, cv::Size(), scale, scale, cv::INTER_AREA);
                } else {
                    imgRgba = frame.clone();
                }
            } else if (imgRgba.empty()) {
                imgRgba = cv::Mat::zeros(720, 1280, CV_8UC3);
            }
        }

        // ORB / SLAM 处理节流
        if (!gBenchmarkCompleted && !gBenchmarkPaused && !frame.empty()) {
            auto now = std::chrono::steady_clock::now();
            double procDt = std::chrono::duration_cast<std::chrono::duration<double>>(now - lastProcessTime).count();
            if (procDt >= processInterval) {
                lastProcessTime = now;
                timeStamp += 1.0 / TARGET_FPS;  // 每个被处理的帧代表 1/30s 视频时间

                cv::cvtColor(frame, imgGr, cv::COLOR_BGR2GRAY);
                cv::Mat imgSmall;
                cv::resize(imgGr, imgSmall,
                           cv::Size((int)ORB_SLAM2::BASE_SLAM_WIDTH,
                                    (int)ORB_SLAM2::BASE_SLAM_HEIGHT));

                auto t0 = std::chrono::steady_clock::now();
                {
                    std::unique_lock<std::mutex> lock(gSlamStateMutex);
                    if (slamSys) {
                        Tcw = slamSys->TrackMonocular(mcv::Mat(imgSmall.rows, imgSmall.cols, MCV_8UC1, imgSmall.data, imgSmall.step), timeStamp);
                        status = slamSys->GetTrackingState();

                        std::lock_guard<std::mutex> lockPoints(gMapDataMutex);
                        if (status == ORB_SLAM2::Tracking::OK) {
                            vMPs = slamSys->GetTrackedMapPoints();
                            vKeys = slamSys->GetTrackedKeyPointsUn();
                        } else {
                            vMPs.clear();
                            vKeys.clear();
                        }
                    }
                }
                auto t1 = std::chrono::steady_clock::now();
                double ms = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count() / 1000.0;

                int numMPs = slamSys ? slamSys->GetNumMapPoints() : 0;
                int numKFs = slamSys ? slamSys->GetNumKeyFrames() : 0;
                MemoryInfo curMem = getMemoryInfo(numMPs, numKFs);

                FrameRecord rec;
                rec.loopId = gCurrentLoop;
                rec.frameId = globalFrameId++;
                rec.timestamp = timeStamp;
                rec.trackingState = status;
                rec.processMs = ms;
                rec.trackedPoints = (int)vMPs.size();
                rec.keypoints = (int)vKeys.size();
                rec.totalMapPoints = numMPs;
                rec.totalKeyframes = numKFs;
                rec.rssMB = curMem.rssMB;
                gRecords.push_back(rec);

                gRssHistory.push_back(curMem.rssMB);
                if (gRssHistory.size() > 100) gRssHistory.erase(gRssHistory.begin());
            }
        }

        // 可视化点云渲染 (加锁保护 vMPs 与地图数据)
        if (!gNoGui && gEnablePointCloudDisplay) {
            std::lock_guard<std::mutex> lockPoints(gMapDataMutex);
            if (status == ORB_SLAM2::Tracking::OK && slamSys->HasMapAlignment()) {
                mcv::Mat TcwAligned = slamSys->GetMapAlignedPose(Tcw);
                std::vector<ORB_SLAM2::MapPoint*> allMapPoints = slamSys->GetAllMapPoints();
                drawAllMapPoints(TcwAligned, allMapPoints, imgRgba, fx, fy, cx, cy, true);
            }
            if (status == ORB_SLAM2::Tracking::OK && !vMPs.empty()) {
                drawTrackedPoints(vKeys, vMPs, imgRgba, cx, cy);
            }
        }

        // 获取最新内存统计
        int numMPs = slamSys ? slamSys->GetNumMapPoints() : 0;
        int numKFs = slamSys ? slamSys->GetNumKeyFrames() : 0;
        MemoryInfo memInfo = getMemoryInfo(numMPs, numKFs);

        // 绘制桌面交互式 UI 面板与内存仪表盘（无头模式跳过）
        if (!gNoGui) {
            drawGUI(imgRgba, status, fps, memInfo, gCurrentLoop, gTargetLoops);

            // 绘制可视化内存分布仪表盘
            if (gShowMemoryPanel) {
                drawMemoryDashboard(imgRgba, memInfo, gRssHistory);
            }

            // 评测完成时绘制综合性能评分卡模态框
            if (gBenchmarkCompleted) {
                drawScoreCardModal(imgRgba, gScoreCard);
            }

            cv::imshow("MenthaAR SLAM Benchmark Engine", imgRgba);

            if (key == -1) {
                char k2 = (char)cv::waitKey(1);
                if (k2 == 27 || k2 == 'q') break;
            }
        }
    }

    std::cout << "[Benchmark] Shutting down SLAM engine..." << std::endl;
    if (slamSys) {
        slamSys->Shutdown();
        delete slamSys;
    }

    std::cout << "[Benchmark] Done. Goodbye!" << std::endl;
    return 0;
}

// 绘制当前帧跟踪到的特征点，青色=新建、绿色=匹配的已加载、红色=未匹配的已加载
void drawTrackedPoints(const std::vector<mcv::KeyPoint>& vKeys, const std::vector<ORB_SLAM2::MapPoint*>& vMPs,
                       cv::Mat& im, float cx, float cy) {
    float scaleX = ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR, scaleY = ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR;
    if (cx > 0.0f && cy > 0.0f) {
        scaleX = (float)im.cols / (ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR * cx);
        scaleY = (float)im.rows / (ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR * cy);
    }

    const int N = (int)vKeys.size();
    for (int i = 0; i < N; i++) {
        if (i >= (int)vMPs.size()) break;
        ORB_SLAM2::MapPoint* pMP = vMPs[i];
        if (pMP) {
            cv::Scalar color = cv::Scalar(ORB_SLAM2::UI_COLOR_NEW_POINT_B, ORB_SLAM2::UI_COLOR_NEW_POINT_G, ORB_SLAM2::UI_COLOR_NEW_POINT_R);
            if (pMP->mbFromLoadedMap) {
                color = cv::Scalar(ORB_SLAM2::UI_COLOR_LOADED_POINT_B, ORB_SLAM2::UI_COLOR_LOADED_POINT_G, ORB_SLAM2::UI_COLOR_LOADED_POINT_R);
            }
            cv::circle(im, cv::Point2f(vKeys[i].pt.x * scaleX, vKeys[i].pt.y * scaleY), ORB_SLAM2::UI_POINT_RADIUS, color, -1);
        }
    }
}

// 绘制所有地图点，用于AR重定位时显示完整点云
void drawAllMapPoints(const mcv::Mat& Tcw, const std::vector<ORB_SLAM2::MapPoint*>& allMapPoints,
                      cv::Mat& im, float fx, float fy, float cx, float cy, bool drawOnlyLoaded) {
    if (Tcw.empty() || allMapPoints.empty() || Tcw.rows < 3 || Tcw.cols < 4)
        return;

    const float R11 = Tcw.at<float>(0, 0), R12 = Tcw.at<float>(0, 1), R13 = Tcw.at<float>(0, 2);
    const float R21 = Tcw.at<float>(1, 0), R22 = Tcw.at<float>(1, 1), R23 = Tcw.at<float>(1, 2);
    const float R31 = Tcw.at<float>(2, 0), R32 = Tcw.at<float>(2, 1), R33 = Tcw.at<float>(2, 2);
    const float tx = Tcw.at<float>(0, 3);
    const float ty = Tcw.at<float>(1, 3);
    const float tz = Tcw.at<float>(2, 3);

    const int imgWidth = im.cols;
    const int imgHeight = im.rows;

    int drawnCount = 0;
    const int maxDrawPoints = ORB_SLAM2::UI_MAX_DRAWN_POINTS;

    const float dispScaleX = (ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR * cx > 0.0f) ? (float)im.cols / (ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR * cx) : ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR;
    const float dispScaleY = (ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR * cy > 0.0f) ? (float)im.rows / (ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR * cy) : ORB_SLAM2::IMAGE_DOWNSCALE_FACTOR;
    const float fx2 = fx * dispScaleX;
    const float fy2 = fy * dispScaleY;
    const float cx2 = cx * dispScaleX;
    const float cy2 = cy * dispScaleY;

    const cv::Scalar colorLoaded(ORB_SLAM2::UI_COLOR_LOADED_POINT_B, ORB_SLAM2::UI_COLOR_LOADED_POINT_G, ORB_SLAM2::UI_COLOR_LOADED_POINT_R);
    const cv::Scalar colorNew(ORB_SLAM2::UI_COLOR_NEW_POINT_B, ORB_SLAM2::UI_COLOR_NEW_POINT_G, ORB_SLAM2::UI_COLOR_NEW_POINT_R);

    for (size_t i = 0; i < allMapPoints.size(); i++) {
        ORB_SLAM2::MapPoint* pMP = allMapPoints[i];
        if (!pMP || pMP->isBad())
            continue;
        if (drawOnlyLoaded && !pMP->mbFromLoadedMap)
            continue;

        mcv::Point3f Pw;
        pMP->GetWorldPos(Pw);

        const float Xw = Pw.x, Yw = Pw.y, Zw = Pw.z;
        const float Xc = R11 * Xw + R12 * Yw + R13 * Zw + tx;
        const float Yc = R21 * Xw + R22 * Yw + R23 * Zw + ty;
        const float Zc = R31 * Xw + R32 * Yw + R33 * Zw + tz;

        if (Zc <= ORB_SLAM2::PROJECT_MIN_DEPTH)
            continue;

        const float invZ = 1.0f / Zc;
        const float u_display = fx2 * Xc * invZ + cx2;
        const float v_display = fy2 * Yc * invZ + cy2;

        if (u_display < 0 || u_display >= imgWidth || v_display < 0 || v_display >= imgHeight)
            continue;

        cv::circle(im, cv::Point2f(u_display, v_display), ORB_SLAM2::UI_CLOUD_POINT_RADIUS,
                   pMP->mbFromLoadedMap ? colorLoaded : colorNew, -1);

        drawnCount++;
        if (drawnCount >= maxDrawPoints)
            break;
    }
}

// 初始化交互式按钮与菜单
void initMenu() {
    menuSections.clear();

    // 第 1 组菜单：地图持久化
    MenuSection mapSec;
    mapSec.title = "Map Persistence";
    mapSec.expanded = true;

    Button btnSave;
    btnSave.label = "Save Map";
    btnSave.color = cv::Scalar(180, 100, 30);
    btnSave.action = []() {
        std::lock_guard<std::mutex> lock(gSlamStateMutex);
        if (slamSys) {
            std::cout << "[Benchmark GUI] Saving map (max 50,000 MPs) to mentha_map.bin..." << std::endl;
            slamSys->SaveMap("mentha_map.bin");
            std::cout << "[Benchmark GUI] Map saved successfully!" << std::endl;
        }
    };

    Button btnLoad;
    btnLoad.label = "Load Map";
    btnLoad.color = cv::Scalar(30, 120, 180);
    btnLoad.action = []() {
        std::lock_guard<std::mutex> lock(gSlamStateMutex);
        if (slamSys) {
            std::cout << "[Benchmark GUI] Loading map from mentha_map.bin..." << std::endl;
            slamSys->LoadMap("mentha_map.bin", 0, false);
            std::cout << "[Benchmark GUI] Map loaded successfully!" << std::endl;
        }
    };

    mapSec.buttons.push_back(btnSave);
    mapSec.buttons.push_back(btnLoad);

    // 第 2 组菜单：显示设置
    MenuSection dispSec;
    dispSec.title = "Display Settings";
    dispSec.expanded = false;

    Button btnToggleP;
    btnToggleP.label = "Toggle Point Cloud";
    btnToggleP.color = cv::Scalar(100, 100, 100);
    btnToggleP.action = []() {
        gEnablePointCloudDisplay = !gEnablePointCloudDisplay;
    };

    Button btnToggleMem;
    btnToggleMem.label = "Toggle Memory Panel";
    btnToggleMem.color = cv::Scalar(140, 60, 140);
    btnToggleMem.action = []() {
        gShowMemoryPanel = !gShowMemoryPanel;
    };

    dispSec.buttons.push_back(btnToggleP);
    dispSec.buttons.push_back(btnToggleMem);

    // 第 3 组菜单：评测控制
    MenuSection benchSec;
    benchSec.title = "Benchmark Controls";
    benchSec.expanded = true;

    Button btnRestart;
    btnRestart.label = "Reset SLAM State";
    btnRestart.color = cv::Scalar(30, 150, 20);
    btnRestart.action = []() {
        std::lock_guard<std::mutex> lock(gSlamStateMutex);
        resetBenchmarkState();
    };

    Button btnExport;
    btnExport.label = "Export Report Now";
    btnExport.color = cv::Scalar(160, 120, 30);
    btnExport.action = []() {
        ScoreCard sc = calculateScoreCard(gRecords, gRecords.size());
        exportReports(gOutputPrefix, sc, gRecords);
    };

    benchSec.buttons.push_back(btnRestart);
    benchSec.buttons.push_back(btnExport);

    menuSections.push_back(mapSec);
    menuSections.push_back(dispSec);
    menuSections.push_back(benchSec);
}

// 将 ROI 裁剪到图像有效范围内，防止过小视频帧（如竖屏/低分辨率视频）导致越界崩溃。
// 返回裁剪后是否仍有有效区域；无效时上层应跳过对应绘制。
static bool clampRoiToImage(cv::Rect& r, const cv::Mat& img) {
    cv::Rect bounds(0, 0, img.cols, img.rows);
    r &= bounds;
    return r.width > 0 && r.height > 0;
}

// 绘制 GUI 仪表盘与抽屉
void drawGUI(cv::Mat& frame, int trackingState, int fps, const MemoryInfo& memInfo, int curLoop, int totalLoops) {
    // 1. 左上角状态仪表盘
    cv::Rect panelRect(15, 15, 300, 155);
    if (clampRoiToImage(panelRect, frame)) {
        cv::Mat panelOverlay(panelRect.size(), frame.type(), cv::Scalar(25, 25, 25));
        cv::addWeighted(panelOverlay, 0.78, frame(panelRect), 0.22, 0, frame(panelRect));
    }
    cv::rectangle(frame, panelRect, cv::Scalar(90, 90, 90), 1, cv::LINE_AA);

    std::string stateStr = "No Input";
    cv::Scalar stateColor(150, 150, 150);
    if (trackingState == ORB_SLAM2::Tracking::NOT_INITIALIZED) {
        stateStr = "Not Initialized";
        stateColor = cv::Scalar(30, 180, 230);
    } else if (trackingState == ORB_SLAM2::Tracking::OK) {
        stateStr = "Tracking OK";
        stateColor = cv::Scalar(30, 230, 30);
    } else if (trackingState == ORB_SLAM2::Tracking::LOST) {
        stateStr = "Tracking Lost";
        stateColor = cv::Scalar(30, 30, 230);
    }

    cv::putText(frame, "MenthaAR Benchmark Dashboard", cv::Point(25, 38), cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    cv::putText(frame, "---------------------------------", cv::Point(25, 48), cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(90, 90, 90), 1, cv::LINE_AA);

    cv::putText(frame, "Loop: ", cv::Point(25, 68), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
    cv::putText(frame, std::to_string(curLoop) + " / " + std::to_string(totalLoops), cv::Point(75, 68), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 215, 0), 1, cv::LINE_AA);

    cv::putText(frame, "SLAM: ", cv::Point(25, 88), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
    cv::putText(frame, stateStr, cv::Point(75, 88), cv::FONT_HERSHEY_SIMPLEX, 0.45, stateColor, 1, cv::LINE_AA);

    cv::putText(frame, "FPS: ", cv::Point(25, 108), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
    cv::putText(frame, std::to_string(fps) + " FPS", cv::Point(75, 108), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 217, 255), 1, cv::LINE_AA);

    int numKFs = slamSys ? slamSys->GetNumKeyFrames() : 0;
    int numMPs = slamSys ? slamSys->GetNumMapPoints() : 0;
    std::string statsStr = "KFs: " + std::to_string(numKFs) + " | MPs: " + std::to_string(numMPs);
    cv::putText(frame, "Map: ", cv::Point(25, 128), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
    cv::putText(frame, statsStr, cv::Point(75, 128), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 136), 1, cv::LINE_AA);

    char ramBuf[64];
    snprintf(ramBuf, sizeof(ramBuf), "RSS: %.1f MB (Peak: %.1f)", memInfo.rssMB, memInfo.peakRssMB);
    cv::putText(frame, "RAM: ", cv::Point(25, 148), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
    cv::putText(frame, ramBuf, cv::Point(75, 148), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(230, 160, 255), 1, cv::LINE_AA);

    // 2. 右侧抽屉
    gFrameWidth = frame.cols;
    int drawerX = frame.cols - kDrawerWidth;

    if (!gDrawerVisible) {
        int tabW = 8, tabH = 96;
        int tabX = frame.cols - tabW, tabY = (frame.rows - tabH) / 2;
        cv::Rect tabRect(tabX, tabY, tabW, tabH);
        if (clampRoiToImage(tabRect, frame)) {
            cv::Mat tabOverlay(tabRect.size(), frame.type(), cv::Scalar(45, 45, 45));
            cv::addWeighted(tabOverlay, 0.65, frame(tabRect), 0.35, 0, frame(tabRect));
        }
        cv::rectangle(frame, tabRect, cv::Scalar(90, 90, 90), 1, cv::LINE_AA);
        for (int i = 0; i < 3; i++) {
            int ly = tabY + tabH / 2 - 7 + i * 7;
            cv::line(frame, cv::Point(tabX + 2, ly), cv::Point(tabX + tabW - 2, ly),
                     cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
        }
        return;
    }

    cv::Rect drawerRect(drawerX, 0, kDrawerWidth, frame.rows);
    if (clampRoiToImage(drawerRect, frame)) {
        cv::Mat drawerOverlay(drawerRect.size(), frame.type(), cv::Scalar(15, 15, 15));
        cv::addWeighted(drawerOverlay, 0.84, frame(drawerRect), 0.16, 0, frame(drawerRect));
    }
    cv::line(frame, cv::Point(drawerX, 0), cv::Point(drawerX, frame.rows), cv::Scalar(60, 60, 60), 1, cv::LINE_AA);

    int currentY = 20;
    int categoryHeight = 32;
    int buttonHeight = 28;
    int spacing = 5;

    for (size_t sIdx = 0; sIdx < menuSections.size(); sIdx++) {
        MenuSection& sec = menuSections[sIdx];
        sec.rect = cv::Rect(drawerX + 10, currentY, kDrawerWidth - 20, categoryHeight);
        bool isHovered = sec.rect.contains(mousePos);

        cv::Scalar catColor = isHovered ? cv::Scalar(75, 75, 75) : cv::Scalar(50, 50, 50);
        cv::rectangle(frame, sec.rect, catColor, -1);
        cv::rectangle(frame, sec.rect, cv::Scalar(90, 90, 90), 1, cv::LINE_AA);

        std::string expandIcon = sec.expanded ? "[-] " : "[+] ";
        cv::putText(frame, expandIcon + sec.title, cv::Point(drawerX + 20, currentY + 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);

        currentY += categoryHeight + spacing;

        if (sec.expanded) {
            for (size_t bIdx = 0; bIdx < sec.buttons.size(); bIdx++) {
                Button& btn = sec.buttons[bIdx];
                btn.rect = cv::Rect(drawerX + 20, currentY, kDrawerWidth - 40, buttonHeight);
                btn.isHovered = btn.rect.contains(mousePos);

                cv::Scalar borderCol = btn.isHovered ? cv::Scalar(255, 255, 255) : cv::Scalar(80, 80, 80);
                cv::Scalar fillCol = btn.color * (btn.isHovered ? 1.3 : 1.0);

                cv::rectangle(frame, btn.rect, fillCol, -1);
                cv::rectangle(frame, btn.rect, borderCol, 1, cv::LINE_AA);

                int textBaseline = 0;
                cv::Size textSize = cv::getTextSize(btn.label, cv::FONT_HERSHEY_SIMPLEX, 0.38, 1, &textBaseline);
                int textX = btn.rect.x + (btn.rect.width - textSize.width) / 2;
                int textY = btn.rect.y + (btn.rect.height + textSize.height) / 2 - 1;

                cv::putText(frame, btn.label, cv::Point(textX, textY),
                            cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);

                currentY += buttonHeight + spacing;
            }
        }
        currentY += spacing;
    }
}

// 绘制可视化内存分布仪表盘，包含堆叠成分柱状图与RSS历史走势曲线
void drawMemoryDashboard(cv::Mat& frame, const MemoryInfo& memInfo, const std::vector<double>& rssHist) {
    int panelW = 340;
    int panelH = 140;
    int panelX = 15;
    int panelY = frame.rows - panelH - 15;

    cv::Rect panelRect(panelX, panelY, panelW, panelH);
    if (panelY < 180) return; // 避免遮挡顶部仪表盘
    if (!clampRoiToImage(panelRect, frame)) return; // 帧过小/过窄时跳过，防止越界

    cv::Mat panelOverlay(panelRect.size(), frame.type(), cv::Scalar(20, 20, 25));
    cv::addWeighted(panelOverlay, 0.82, frame(panelRect), 0.18, 0, frame(panelRect));
    cv::rectangle(frame, panelRect, cv::Scalar(100, 100, 120), 1, cv::LINE_AA);

    // 标题
    cv::putText(frame, "Visual Memory Occupancy Map", cv::Point(panelX + 12, panelY + 22),
                cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 220, 255), 1, cv::LINE_AA);

    // 1. 分色堆叠比例条
    int barX = panelX + 12;
    int barY = panelY + 32;
    int barW = panelW - 24;
    int barH = 14;
    cv::rectangle(frame, cv::Rect(barX, barY, barW, barH), cv::Scalar(40, 40, 40), -1);

    double totalRss = std::max(0.1, memInfo.rssMB);
    double mpRatio = std::min(1.0, memInfo.mpMemMB / totalRss);
    double kfRatio = std::min(1.0 - mpRatio, memInfo.kfMemMB / totalRss);
    double bufRatio = std::min(1.0 - mpRatio - kfRatio, memInfo.bufferMemMB / totalRss);
    double othRatio = std::max(0.0, 1.0 - (mpRatio + kfRatio + bufRatio));

    int wMP = (int)(barW * mpRatio);
    int wKF = (int)(barW * kfRatio);
    int wBuf = (int)(barW * bufRatio);
    int wOth = barW - (wMP + wKF + wBuf);

    int curX = barX;
    if (wMP > 0) {
        cv::rectangle(frame, cv::Rect(curX, barY, wMP, barH), cv::Scalar(255, 200, 0), -1); // 青色-地图点
        curX += wMP;
    }
    if (wKF > 0) {
        cv::rectangle(frame, cv::Rect(curX, barY, wKF, barH), cv::Scalar(255, 100, 50), -1); // 深蓝-关键帧
        curX += wKF;
    }
    if (wBuf > 0) {
        cv::rectangle(frame, cv::Rect(curX, barY, wBuf, barH), cv::Scalar(50, 180, 255), -1); // 橙色-缓冲区
        curX += wBuf;
    }
    if (wOth > 0) {
        cv::rectangle(frame, cv::Rect(curX, barY, wOth, barH), cv::Scalar(140, 140, 140), -1); // 灰色-其他
    }
    cv::rectangle(frame, cv::Rect(barX, barY, barW, barH), cv::Scalar(180, 180, 180), 1, cv::LINE_AA);

    // 分色图例
    int legY = panelY + 58;
    cv::rectangle(frame, cv::Rect(panelX + 12, legY - 8, 8, 8), cv::Scalar(255, 200, 0), -1);
    cv::putText(frame, "MPs", cv::Point(panelX + 24, legY), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(220, 220, 220), 1);

    cv::rectangle(frame, cv::Rect(panelX + 70, legY - 8, 8, 8), cv::Scalar(255, 100, 50), -1);
    cv::putText(frame, "KFs", cv::Point(panelX + 82, legY), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(220, 220, 220), 1);

    cv::rectangle(frame, cv::Rect(panelX + 125, legY - 8, 8, 8), cv::Scalar(50, 180, 255), -1);
    cv::putText(frame, "Buffers", cv::Point(panelX + 137, legY), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(220, 220, 220), 1);

    cv::rectangle(frame, cv::Rect(panelX + 205, legY - 8, 8, 8), cv::Scalar(140, 140, 140), -1);
    cv::putText(frame, "Engine", cv::Point(panelX + 217, legY), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(220, 220, 220), 1);

    // 2. RSS 历史走势曲线图
    int graphX = panelX + 12;
    int graphY = panelY + 68;
    int graphW = panelW - 24;
    int graphH = panelH - 78;
    cv::rectangle(frame, cv::Rect(graphX, graphY, graphW, graphH), cv::Scalar(30, 30, 35), -1);
    cv::rectangle(frame, cv::Rect(graphX, graphY, graphW, graphH), cv::Scalar(60, 60, 70), 1, cv::LINE_AA);

    if (rssHist.size() >= 2) {
        double minRss = *std::min_element(rssHist.begin(), rssHist.end());
        double maxRss = *std::max_element(rssHist.begin(), rssHist.end());
        if (maxRss - minRss < 5.0) {
            maxRss = minRss + 5.0;
        }

        std::vector<cv::Point> pts;
        pts.reserve(rssHist.size());
        for (size_t i = 0; i < rssHist.size(); ++i) {
            float px = graphX + (float)i / (rssHist.size() - 1) * graphW;
            float py = graphY + graphH - (float)((rssHist[i] - minRss) / (maxRss - minRss)) * (graphH - 4) - 2;
            pts.push_back(cv::Point(px, py));
        }

        for (size_t i = 0; i < pts.size() - 1; ++i) {
            cv::line(frame, pts[i], pts[i + 1], cv::Scalar(0, 255, 180), 1, cv::LINE_AA);
        }

        char minMaxStr[64];
        snprintf(minMaxStr, sizeof(minMaxStr), "%.1f MB", maxRss);
        cv::putText(frame, minMaxStr, cv::Point(graphX + 4, graphY + 12), cv::FONT_HERSHEY_SIMPLEX, 0.32, cv::Scalar(180, 180, 180), 1);
    }
}

// 评测完成时绘制综合性能评分卡模态窗口（自适应任意分辨率）
void drawScoreCardModal(cv::Mat& frame, const ScoreCard& card) {
    // 设计基准尺寸（s=1.0 时模态框大小，用于 1280x720 等宽屏）
    const float baseW = 520.0f, baseH = 340.0f;
    const int margin = 10;

    // 根据当前帧大小计算等比缩放系数：小帧自动缩小以完整显示，
    // 大帧不放大（保持设计尺寸），避免任何分辨率下越界。
    float s = std::min(1.0f,
                       std::min((float)(frame.cols - 2 * margin) / baseW,
                                (float)(frame.rows - 2 * margin) / baseH));
    if (s <= 0.0f) return; // 帧过小无法显示

    const int modalW = (int)std::lround(baseW * s);
    const int modalH = (int)std::lround(baseH * s);
    const int modalX = (frame.cols - modalW) / 2;
    const int modalY = (frame.rows - modalH) / 2;

    // 坐标 / 尺寸 / 字号 / 线宽统一按 s 等比缩放，保证布局在任意分辨率下完整
    auto SX = [&](float v) { return modalX + (int)std::lround(v * s); };
    auto SY = [&](float v) { return modalY + (int)std::lround(v * s); };
    auto SW = [&](float v) { return (int)std::lround(v * s); };
    auto FS = [&](float v) { return std::max(0.2f, v * s); };          // 字号（最小 0.2 保证可读）
    auto TH = [&](float v) { return std::max(1, (int)std::lround(v * s)); }; // 线宽 / 字粗

    // 背景整体压暗，突出评分卡（模态效果）
    cv::Mat dim(frame.size(), frame.type(), cv::Scalar(0, 0, 0));
    cv::addWeighted(dim, 0.35, frame, 0.65, 0, frame);

    cv::Rect modalRect(modalX, modalY, modalW, modalH);
    cv::Mat overlay(modalRect.size(), frame.type(), cv::Scalar(15, 15, 20));
    cv::addWeighted(overlay, 0.88, frame(modalRect), 0.12, 0, frame(modalRect));
    cv::rectangle(frame, modalRect, cv::Scalar(0, 215, 255), TH(2), cv::LINE_AA);

    // 标题与分隔线
    cv::putText(frame, "SLAM BENCHMARK COMPREHENSIVE SCORECARD",
                cv::Point(SX(25), SY(38)), cv::FONT_HERSHEY_SIMPLEX, FS(0.52),
                cv::Scalar(255, 255, 255), TH(1), cv::LINE_AA);
    cv::line(frame, cv::Point(SX(25), SY(48)), cv::Point(SX(495), SY(48)),
             cv::Scalar(80, 80, 90), TH(1), cv::LINE_AA);

    // 左侧：总分 Badge（按等级着色）
    cv::Scalar gradeColor(0, 255, 136); // 翠绿-S+/S/A
    if (card.grade == "B") gradeColor = cv::Scalar(0, 215, 255);
    else if (card.grade == "C") gradeColor = cv::Scalar(30, 180, 230);
    else if (card.grade == "D") gradeColor = cv::Scalar(30, 30, 230);

    cv::Rect badgeRect(SX(30), SY(65), SW(140), SW(120));
    cv::rectangle(frame, badgeRect, cv::Scalar(30, 30, 40), -1);
    cv::rectangle(frame, badgeRect, gradeColor, TH(2), cv::LINE_AA);

    char scoreStr[32];
    snprintf(scoreStr, sizeof(scoreStr), "%.1f", card.overallScore);
    cv::putText(frame, scoreStr, cv::Point(badgeRect.x + SW(25), badgeRect.y + SW(55)),
                cv::FONT_HERSHEY_SIMPLEX, FS(1.2), cv::Scalar(255, 255, 255), TH(2), cv::LINE_AA);
    cv::putText(frame, "Grade " + card.grade, cv::Point(badgeRect.x + SW(32), badgeRect.y + SW(95)),
                cv::FONT_HERSHEY_SIMPLEX, FS(0.7), gradeColor, TH(2), cv::LINE_AA);

    // 右侧：4 项维度分拆条形图
    int barX = SX(190);
    int barY = SY(75);
    int barW = SW(280);
    int barH = SW(10);

    auto drawSubBar = [&](const std::string& label, double val, int yOff) {
        cv::putText(frame, label, cv::Point(barX, barY + yOff), cv::FONT_HERSHEY_SIMPLEX, FS(0.38),
                    cv::Scalar(220, 220, 220), TH(1));
        char vStr[16];
        snprintf(vStr, sizeof(vStr), "%.1f", val);
        cv::putText(frame, vStr, cv::Point(barX + barW - SW(35), barY + yOff), cv::FONT_HERSHEY_SIMPLEX, FS(0.38),
                    cv::Scalar(0, 220, 255), TH(1));

        cv::Rect bR(barX, barY + yOff + SW(6), barW, barH);
        cv::rectangle(frame, bR, cv::Scalar(40, 40, 50), -1);
        int fillW = (int)(barW * (val / 100.0));
        if (fillW > 0) {
            cv::rectangle(frame, cv::Rect(barX, barY + yOff + SW(6), fillW, barH), cv::Scalar(0, 215, 255), -1);
        }
        cv::rectangle(frame, bR, cv::Scalar(80, 80, 90), TH(1));
    };

    drawSubBar("Tracking Quality (40%)", card.trackingScore, 0);
    drawSubBar("Real-Time Latency (30%)", card.latencyScore, SW(30));
    drawSubBar("Map Stability (20%)", card.stabilityScore, SW(60));
    drawSubBar("Memory Health (10%)", card.memoryScore, SW(90));

    // 下方核心数据指标
    cv::line(frame, cv::Point(SX(25), SY(215)), cv::Point(SX(495), SY(215)),
             cv::Scalar(80, 80, 90), TH(1), cv::LINE_AA);

    char line1[128], line2[128];
    snprintf(line1, sizeof(line1), "Frames: %d | OK Ratio: %.1f%% | Mean Latency: %.2f ms",
             card.totalFrames, card.okRatio, card.meanMs);
    snprintf(line2, sizeof(line2), "Final Map: %d MPs, %d KFs | Peak Memory: %.1f MB",
             card.finalMPs, card.finalKFs, card.peakRssMB);

    cv::putText(frame, line1, cv::Point(SX(30), SY(242)), cv::FONT_HERSHEY_SIMPLEX, FS(0.42),
                cv::Scalar(220, 220, 220), TH(1), cv::LINE_AA);
    cv::putText(frame, line2, cv::Point(SX(30), SY(268)), cv::FONT_HERSHEY_SIMPLEX, FS(0.42),
                cv::Scalar(220, 220, 220), TH(1), cv::LINE_AA);

    // 底部操作提示
    cv::rectangle(frame, cv::Rect(SX(20), SY(295), SW(480), SW(30)), cv::Scalar(35, 35, 45), -1);
    cv::putText(frame, "Press 'ESC' / 'q' to exit or click 'Restart Benchmark' in drawer",
                cv::Point(SX(45), SY(315)), cv::FONT_HERSHEY_SIMPLEX, FS(0.4),
                cv::Scalar(0, 255, 255), TH(1), cv::LINE_AA);
}

// 鼠标响应
void onMouse(int event, int x, int y, int flags, void* userdata) {
    mousePos = cv::Point(x, y);

    if (event == cv::EVENT_MOUSEMOVE) {
        int drawerX = gFrameWidth - kDrawerWidth;
        if (x >= gFrameWidth - kDrawerHotZone) {
            gDrawerVisible = true;
        } else if (gDrawerVisible && x < drawerX - kDrawerHotZone) {
            gDrawerVisible = false;
        }
    }

    if (event == cv::EVENT_LBUTTONDOWN) {
        if (!gDrawerVisible) return;

        for (auto& sec : menuSections) {
            if (sec.rect.contains(mousePos)) {
                sec.expanded = !sec.expanded;
                return;
            }

            if (sec.expanded) {
                for (auto& btn : sec.buttons) {
                    if (btn.rect.contains(mousePos)) {
                        btn.action();
                        return;
                    }
                }
            }
        }
    }
}