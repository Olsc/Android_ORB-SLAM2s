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

#include "MenthaProfiler.h"
#include "../include/Config.h"
#include <fstream>
#include <mutex>
#include <unordered_map>
#include <iostream>
#include <thread>
#include <queue>
#include <condition_variable>

#ifdef MENTHA_DEVELOP_MODE

namespace Mentha {

#pragma pack(push, 1)
// 事件记录结构体
struct EventRecord {
    uint32_t nameId; // 函数名称ID
    uint32_t threadId; // 线程ID
    uint64_t timestamp; // 纳秒时间戳
    EventType type; // 事件类型 (开始/结束)
};
#pragma pack(pop)

struct Profiler::Impl {
    std::ofstream outFile; // 输出文件流
    std::mutex mutex; // 互斥锁，保护队列和映射表
    std::unordered_map<std::string, uint32_t> nameMap; // 函数名与ID的映射
    uint32_t nextNameId = 0;

    std::atomic<bool> running{false}; // 运行标志
    std::thread writerThread; // 后台写入线程
    std::queue<EventRecord> eventQueue; // 事件缓冲区队列
    std::condition_variable cv; // 条件变量，用于同步写入线程

    // 后台写入循环
    void WriterLoop() {
        while (running || !eventQueue.empty()) {
            std::vector<EventRecord> batch;
            {
                std::unique_lock<std::mutex> lock(mutex);
                cv.wait_for(lock, std::chrono::milliseconds(ORB_SLAM2::PROFILER_WAIT_TIMEOUT_MS), [this] {
                    return !eventQueue.empty() || !running;
                });

                // 批量提取事件记录
                while (!eventQueue.empty() && batch.size() < ORB_SLAM2::PROFILER_BATCH_MAX) {
                    batch.push_back(eventQueue.front());
                    eventQueue.pop();
                }
            }

            if (!batch.empty()) {
                // 写盘与 WriteEvent 的"名称映射立即落盘"互斥（ofstream 非线程安全，两线程并发 write 会交错损坏文件）
                std::lock_guard<std::mutex> writeLock(mutex);
                for (const auto& event : batch) {
                    uint8_t eventMarker = ORB_SLAM2::PROFILER_EVENT_MARKER; // 事件标记
                    outFile.write(reinterpret_cast<const char*>(&eventMarker), 1);
                    outFile.write(reinterpret_cast<const char*>(&event), sizeof(EventRecord));
                }
                outFile.flush(); // 实时保存到磁盘，防止崩溃丢失
            }
        }
    }
};

Profiler& Profiler::Get() {
    static Profiler instance;
    return instance;
}

void Profiler::Initialize(const std::string& outputFile) {
    if (pImpl) return;
    pImpl = new Impl();
    pImpl->outFile.open(outputFile, std::ios::binary);

    // 写入文件头：魔数 + 版本号
    uint32_t magic = ORB_SLAM2::PROFILER_MAGIC; // 'VPRO'
    uint32_t version = ORB_SLAM2::PROFILER_VERSION;
    pImpl->outFile.write(reinterpret_cast<const char*>(&magic), 4);
    pImpl->outFile.write(reinterpret_cast<const char*>(&version), 4);

    pImpl->running = true;
    pImpl->writerThread = std::thread(&Impl::WriterLoop, pImpl);
}

void Profiler::Shutdown() {
    if (!pImpl) return;
    {
        std::lock_guard<std::mutex> lock(pImpl->mutex);
        pImpl->running = false;
    }
    pImpl->cv.notify_all();
    if (pImpl->writerThread.joinable()) {
        pImpl->writerThread.join();
    }

    pImpl->outFile.close();
    delete pImpl;
    pImpl = nullptr;
}

void Profiler::WriteEvent(const char* name, EventType type) {
    if (!pImpl || !pImpl->running) return;

    // 获取当前线程ID (使用 hash 确保唯一性)
    static thread_local uint32_t tid = static_cast<uint32_t>(std::hash<std::thread::id>{}(std::this_thread::get_id()));

    uint32_t nameId;
    {
        std::lock_guard<std::mutex> lock(pImpl->mutex);
        auto it = pImpl->nameMap.find(name);
        if (it == pImpl->nameMap.end()) {
            nameId = pImpl->nextNameId++;
            pImpl->nameMap[name] = nameId;

            // 立即将字符串映射写入文件，确保崩溃后仍可解析
            uint8_t mapMarker = ORB_SLAM2::PROFILER_MAP_MARKER; // 名称映射记录标记
            pImpl->outFile.write(reinterpret_cast<const char*>(&mapMarker), 1);
            pImpl->outFile.write(reinterpret_cast<const char*>(&nameId), 4);
            uint32_t len = strlen(name);
            pImpl->outFile.write(reinterpret_cast<const char*>(&len), 4);
            pImpl->outFile.write(name, len);
        } else {
            nameId = it->second;
        }

        pImpl->eventQueue.push({nameId, tid, GetTimestampNS(), type});
        // 仅当队列积压达到半批时才唤醒写线程（时间戳在入队时已捕获，落盘延迟不影响精度）；超时兜底低流量场景
        if (pImpl->eventQueue.size() >= ORB_SLAM2::PROFILER_BATCH_MAX / 2)
            pImpl->cv.notify_one();
    }
}

Profiler::~Profiler() {
    Shutdown();
}

} // namespace ORB_SLAM2

#endif // MENTHA_DEVELOP_MODE