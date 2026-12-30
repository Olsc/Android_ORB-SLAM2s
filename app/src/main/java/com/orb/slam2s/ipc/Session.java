/*
 * Copyright (C) 2026 Olsc <OlscStudio@outlook.com>
 *
 * This file is part of the Android ORB-SLAM2s IPC client.
 *
 * Dual-licensed under the Apache License, Version 2.0 (the "Apache License")
 * or the GNU General Public License, version 3 (the "GPLv3").
 *
 * Under the Apache License, Version 2.0:
 *   Licensed under the Apache License, Version 2.0 (the "License");
 *   you may not use this file except in compliance with the License.
 *   You may obtain a copy of the License at
 *       http://www.apache.org/licenses/LICENSE-2.0
 *   Unless required by applicable law or agreed to in writing, software
 *   distributed under the License is distributed on an "AS IS" BASIS,
 *   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *
 * Under the GPLv3:
 *   This program is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation, either version 3 of the License, or
 *   (at your option) any later version.
 *   See <https://www.gnu.org/licenses/> for details.
 */
package com.orb.slam2s.ipc;

import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.ServiceConnection;
import android.os.IBinder;
import android.os.ParcelFileDescriptor;
import android.os.RemoteException;
import android.util.Log;

import com.orb.slam2s.BuildConfig;
import com.orb.slam2s.util.MapManager;

import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.List;

// SDK 内部实现：服务绑定、控制指令下发、共享内存收发帧与结果。
final class Session {
    private static final String TAG = "MenthaAR";

    // SLAM 服务组件类名，运行在独立进程 :slam_process。
    // 完整版：服务与 App 同包；服务版：服务在独立 APK（BuildConfig.MENTHAAR_SERVICE_PACKAGE）中。
    private static final String SERVICE_CLASS = "com.orb.slam2s.ipc.SlamService";

    interface Observer {
        // 服务已连接，且已下发引擎初始化指令。
        void onConnected();

        // 服务进程断开。
        void onDisconnected();

        // 绑定请求被系统拒绝（服务包已安装但被自启动管理等机制拦截）。
        void onBindFailed();
    }

    private final Context appContext;

    private volatile ISlamService service;
    private volatile boolean timedPose;
    private volatile int mountDegrees;
    private volatile boolean frontFacing;
    private volatile boolean bindRequested;

    private volatile Observer observer;

    private volatile SharedMemoryBuffer frameBuffer;
    // 引擎初始化且调用方配置下发完成后才接受帧，防止未 initSLAM 的服务进程消耗帧序号。
    private volatile boolean framesAllowed;
    private final Object frameLock = new Object();
    private int lastSeq;
    private boolean attachPending;      // 重连后需要把已有共享内存重新交给新服务进程
    private ByteBuffer scratchBuffer;   // API < 27 无直接映射时的中转缓冲
    private byte[] copyBuffer;          // 中转缓冲拷入共享内存时的复用数组

    private final ServiceConnection connection = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder binder) {
            if (!bindRequested) return;
            final ISlamService s = ISlamService.Stub.asInterface(binder);
            Log.i(TAG, "SLAM 服务已连接");
            // 每次连接均发送幂等的引擎初始化指令。
            try {
                s.initSLAM();
            } catch (RemoteException e) {
                Log.e(TAG, "初始化 SLAM 失败: " + e.getMessage());
            }
            // 先发送初始化指令，再发布服务引用。
            try {
                timedPose = s.getPoseProtocolVersion() >= 1;
            } catch (RemoteException | RuntimeException oldService) {
                timedPose = false;
            }
            service = s;
            framesAllowed = false;
            // 标记共享缓冲需要重新挂接，由送帧线程传递文件描述符。
            synchronized (frameLock) {
                if (frameBuffer != null) {
                    attachPending = true;
                }
            }
            final Observer o = observer;
            if (o != null) o.onConnected();
        }

        @Override
        public void onServiceDisconnected(ComponentName name) {
            service = null;
            framesAllowed = false;
            Log.w(TAG, "SLAM 服务已断开");
            final Observer o = observer;
            if (o != null) o.onDisconnected();
        }

        @Override
        public void onNullBinding(ComponentName name) {
            // 部分 ROM（如 MIUI）在子进程频繁崩溃后会拒绝拉起服务，返回空 binder
            handleBindingFailure("SLAM 服务返回空 binder，绑定失败", name);
        }

        @Override
        public void onBindingDied(ComponentName name) {
            handleBindingFailure("SLAM 服务绑定失效（进程死亡）", name);
        }
    };

    Session(Context context) {
        this.appContext = context.getApplicationContext();
    }

    void setObserver(Observer observer) {
        this.observer = observer;
    }

    // 绑定失败/失效：清理注册标记并通知调用方连接已断开（系统限制无法自动恢复时由用户重启应用）。
    private synchronized void handleBindingFailure(String reason, ComponentName name) {
        service = null;
        bindRequested = false;
        try {
            appContext.unbindService(connection);
        } catch (IllegalArgumentException ignored) {
            // 绑定已由系统清理
        }
        Log.e(TAG, reason + ": " + name);
        final Observer o = observer;
        if (o != null) o.onDisconnected();
    }

    boolean isConnected() {
        return service != null;
    }

    // 由调用方在引擎初始化 + 配置下发完成后开启送帧
    void setFramesAllowed(boolean allowed) {
        framesAllowed = allowed;
    }

    // 是否已发起绑定（绑定中或已连接）。
    boolean isBinding() {
        return bindRequested;
    }

    // 服务所在包名；空配置表示与 App 同包（完整版）。
    static String servicePackage(Context context) {
        final String pkg = BuildConfig.MENTHAAR_SERVICE_PACKAGE;
        return pkg.isEmpty() ? context.getPackageName() : pkg;
    }

    // 服务包是否已安装（完整版恒为 true）。
    static boolean isServiceInstalled(Context context) {
        final String pkg = servicePackage(context);
        if (pkg.equals(context.getPackageName())) return true;
        try {
            context.getPackageManager().getPackageInfo(pkg, 0);
            return true;
        } catch (android.content.pm.PackageManager.NameNotFoundException e) {
            return false;
        }
    }

    // 绑定服务，每次（重）连接都会自动初始化引擎。
    void bind() {
        synchronized (this) {
            if (bindRequested) return;
            Intent intent = new Intent();
            intent.setComponent(new ComponentName(servicePackage(appContext), SERVICE_CLASS));
            try {
                // BIND_IMPORTANT：服务进程的调度优先级跟随前台 App。服务在独立 APK 时，缺少该标志会被系统归入受限 CPU 组
                bindRequested = appContext.bindService(intent, connection,
                        Context.BIND_AUTO_CREATE | Context.BIND_IMPORTANT);
            } catch (SecurityException e) {
                // 服务包与本 App 签名不一致，缺少绑定权限
                Log.e(TAG, "无权绑定 SLAM 服务（签名需与服务包一致）: " + e.getMessage());
                bindRequested = false;
            }
            if (!bindRequested) {
                Log.e(TAG, "绑定 SLAM 服务失败：服务包未安装、未声明或被系统限制");
                try {
                    appContext.unbindService(connection);
                } catch (IllegalArgumentException ignored) {
                    // bindService 失败时仍需解绑，未注册则忽略
                }
                final Observer o = observer;
                if (o != null) o.onBindFailed();
            }
        }
    }

    // 解绑服务并释放共享内存。重复调用是安全的。
    void unbind() {
        synchronized (this) {
            service = null;
            framesAllowed = false;
            if (bindRequested) {
                bindRequested = false;
                try {
                    appContext.unbindService(connection);
                } catch (IllegalArgumentException e) {
                    Log.w(TAG, "解绑 SLAM 服务失败: " + e.getMessage());
                }
            }
        }
        synchronized (frameLock) {
            if (frameBuffer != null) {
                frameBuffer.close();
                frameBuffer = null;
            }
            lastSeq = 0;
            attachPending = false;
        }
    }

    void setCameraMount(int degrees, boolean front) {
        synchronized (frameLock) {
            mountDegrees = degrees;
            frontFacing = front;
        }
        if (timedPose) return;
        ISlamService s = service;
        if (s == null) return;
        try {
            s.setCameraImageRotation(degrees);
        } catch (RemoteException e) {
            Log.e(TAG, "设置相机旋转角失败: " + e.getMessage());
        }
    }

    void setPoseAssistEnabled(boolean enabled) {
        ISlamService s = service;
        if (s == null) return;
        try {
            s.set3DofAssistEnabled(enabled);
        } catch (RemoteException e) {
            Log.e(TAG, "切换姿态辅助失败: " + e.getMessage());
        }
    }

    void setPoseAssistReversed(boolean reversed) {
        ISlamService s = service;
        if (s == null) return;
        try {
            s.setSensorReverse(reversed);
        } catch (RemoteException e) {
            Log.e(TAG, "设置传感器方向失败: " + e.getMessage());
        }
    }

    int getPoseAssistDof() {
        ISlamService s = service;
        if (s == null) return 0;
        try {
            return s.getSensorDof();
        } catch (RemoteException e) {
            Log.e(TAG, "读取姿态传感器能力失败: " + e.getMessage());
            return 0;
        }
    }

    void setPointCloudVisible(boolean visible) {
        ISlamService s = service;
        if (s == null) return;
        try {
            s.setPointCloudDisplay(visible);
        } catch (RemoteException e) {
            Log.e(TAG, "切换点云显示失败: " + e.getMessage());
        }
    }

    void detectPlane() {
        ISlamService s = service;
        if (s == null) return;
        try {
            s.detectPlane();
        } catch (RemoteException e) {
            Log.e(TAG, "平面检测失败: " + e.getMessage());
        }
    }

    void setArObjectScale(float scale) {
        ISlamService s = service;
        if (s == null) return;
        try {
            s.updateArObjectScale(scale);
        } catch (RemoteException e) {
            Log.e(TAG, "设置 AR 物体缩放失败: " + e.getMessage());
        }
    }

    // 客户端创建暂存文件，通过 PFD 向服务传递写入目标。
    MenthaAR.MapStatus saveMap(String path, float[] objectState) {
        ISlamService s = service;
        MenthaAR.MapStatus status = checkMapProtocol(s);
        if (status != MenthaAR.MapStatus.SUCCESS) return status;
        try {
            File target = new File(path).getAbsoluteFile();
            File parent = target.getParentFile();
            if (parent == null || (!parent.isDirectory() && !parent.mkdirs() && !parent.isDirectory())) {
                return MenthaAR.MapStatus.FAILED;
            }
            File staged = File.createTempFile(".map-", ".tmp", parent);
            File stagedInfo = new File(staged.getPath() + ".arinfo");
            try {
                int mode = ParcelFileDescriptor.MODE_WRITE_ONLY | ParcelFileDescriptor.MODE_CREATE;
                try (ParcelFileDescriptor mapOut = ParcelFileDescriptor.open(staged, mode);
                     ParcelFileDescriptor arInfoOut = ParcelFileDescriptor.open(stagedInfo, mode)) {
                    if (!s.saveMapAndWait(mapOut, arInfoOut)) return MenthaAR.MapStatus.FAILED;
                    mapOut.getFileDescriptor().sync();
                    arInfoOut.getFileDescriptor().sync();
                }
                if (objectState != null) MapManager.writeArObjectState(staged.getPath(), objectState);
                MapManager.installSavedMap(staged, target, objectState != null);
                return MenthaAR.MapStatus.SUCCESS;
            } finally {
                MapManager.deleteTemporaryFile(staged);
                MapManager.deleteTemporaryFile(stagedInfo);
                if (objectState != null) {
                    MapManager.deleteTemporaryFile(new File(staged.getPath() + MapManager.AR_OBJECT_STATE_EXT));
                }
            }
        } catch (IOException | RemoteException | RuntimeException e) {
            Log.e(TAG, "保存地图失败", e);
            return MenthaAR.MapStatus.FAILED;
        }
    }

    // 以已成功加载的数量作为地图 ID，首次成功加载时替换当前地图。
    MenthaAR.MapStatus loadMaps(List<String> paths, List<String> loaded) {
        ISlamService s = service;
        MenthaAR.MapStatus status = checkMapProtocol(s);
        if (status != MenthaAR.MapStatus.SUCCESS) return status;
        for (String path : paths) {
            if (s != service) break;
            File map = new File(path);
            File arInfo = new File(path + ".arinfo");
            try {
                MapManager.recoverPendingSave(map);
                try (ParcelFileDescriptor mapIn = ParcelFileDescriptor.open(map, ParcelFileDescriptor.MODE_READ_ONLY);
                     ParcelFileDescriptor arInfoIn = arInfo.exists()
                             ? ParcelFileDescriptor.open(arInfo, ParcelFileDescriptor.MODE_READ_ONLY) : null) {
                    if (s.loadMapAndWait(mapIn, arInfoIn, loaded.size(), !loaded.isEmpty())) loaded.add(path);
                }
            } catch (IOException | RemoteException | RuntimeException e) {
                Log.e(TAG, "加载地图失败: " + path, e);
            }
        }
        return loaded.size() == paths.size() ? MenthaAR.MapStatus.SUCCESS : MenthaAR.MapStatus.FAILED;
    }

    private static MenthaAR.MapStatus checkMapProtocol(ISlamService service) {
        if (service == null) return MenthaAR.MapStatus.FAILED;
        try {
            return service.getMapProtocolVersion() >= 1 ? MenthaAR.MapStatus.SUCCESS : MenthaAR.MapStatus.UPDATE_SERVICE;
        } catch (RemoteException | RuntimeException e) {
            return service.asBinder().isBinderAlive() ? MenthaAR.MapStatus.UPDATE_SERVICE : MenthaAR.MapStatus.FAILED;
        }
    }

    int[] getMapStats() {
        ISlamService s = service;
        if (s == null) return null;
        try {
            return s.getMapStats();
        } catch (RemoteException e) {
            Log.e(TAG, "读取地图统计失败: " + e.getMessage());
            return null;
        }
    }

    // 提交一帧灰度图（内部拷贝到共享内存）。
    boolean submitFrame(byte[] gray, int width, int height, long captureTimeNs) {
        if (gray == null || width <= 0 || height <= 0 || gray.length < width * height) return false;
        synchronized (frameLock) {
            final int seq = prepareFrameLocked(width, height);
            if (seq <= 0) return false;
            final int index = seq & 1;
            if (!frameBuffer.writeFrame(gray, index, width, height)) return false;
            return commitFrameLocked(seq, index, width, height, captureTimeNs);
        }
    }

    // 获取可写帧槽位；null 表示未接收，写完须调用 submitFrame 提交。
    MenthaAR.Frame acquireFrame(int width, int height) {
        if (width <= 0 || height <= 0) return null;
        synchronized (frameLock) {
            final int seq = prepareFrameLocked(width, height);
            if (seq <= 0) return null;
            final int index = seq & 1;
            final ByteBuffer slice = frameBuffer.sliceFrame(index, width, height);
            if (slice != null) {
                return new MenthaAR.Frame(slice, width, height, seq, index, false);
            }
            // API < 27 的 MemoryFile 没有直接映射：给一块 direct 中转缓冲，提交时再拷入共享内存
            final int size = width * height;
            if (scratchBuffer == null || scratchBuffer.capacity() < size) {
                scratchBuffer = ByteBuffer.allocateDirect(size);
            }
            scratchBuffer.clear();
            scratchBuffer.limit(size);
            return new MenthaAR.Frame(scratchBuffer, width, height, seq, index, true);
        }
    }

    // 提交 acquireFrame 得到的帧。
    boolean submitFrame(MenthaAR.Frame frame, long captureTimeNs) {
        if (frame == null) return false;
        synchronized (frameLock) {
            if (frameBuffer == null || service == null) return false;
            // 校验帧序号与共享缓冲的尺寸。
            if (frame.seq != lastSeq + 1
                    || frameBuffer.frameWidth() != frame.width
                    || frameBuffer.frameHeight() != frame.height) {
                return false;
            }
            if (frame.needsCopy) {
                final int size = frame.width * frame.height;
                if (copyBuffer == null || copyBuffer.length < size) {
                    copyBuffer = new byte[size];
                }
                frame.gray.position(0);
                frame.gray.get(copyBuffer, 0, size);
                if (!frameBuffer.writeFrame(copyBuffer, frame.bufferIndex, frame.width, frame.height)) {
                    return false;
                }
            }
            return commitFrameLocked(frame.seq, frame.bufferIndex, frame.width, frame.height, captureTimeNs);
        }
    }

    boolean supportsHoldView() {
        return timedPose && service != null;
    }

    boolean readHoldView(int seq, long targetTimeNs, float[] view) {
        final ISlamService s = service;
        if (s == null || !timedPose) return false;
        try {
            return s.readHoldView(seq, targetTimeNs, view);
        } catch (RemoteException | RuntimeException e) {
            return false;
        }
    }

    boolean readResult(float[] outMvp, int[] outStatus) {
        final SharedMemoryBuffer buffer = frameBuffer;
        return buffer != null && buffer.readResult(outMvp, outStatus);
    }

    int readPointCloudVersion(float[] out, int expected) {
        final SharedMemoryBuffer buffer = frameBuffer;
        return buffer != null ? buffer.readPointCloud(out, out.length, true, expected) : 0;
    }

    int readPointCloud(float[] out, int maxFloats) {
        final SharedMemoryBuffer buffer = frameBuffer;
        return buffer != null ? buffer.readPointCloud(out, maxFloats) : 0;
    }

    // 最新结果序号；无共享内存时返回 -1（表示无数据）。
    int readSlamDoneSeq() {
        final SharedMemoryBuffer buffer = frameBuffer;
        return buffer != null ? buffer.readSlamDoneSeq() : -1;
    }

    // 持 frameLock 创建/挂接共享内存并做背压检查，返回帧序号，0 表示丢弃。
    private int prepareFrameLocked(int width, int height) {
        if (service == null || !framesAllowed) return 0;

        // 服务进程重建后，先把已有缓冲重新交给它
        if (attachPending) {
            attachPending = false;
            if (frameBuffer != null) {
                attachFrameBufferLocked();
            }
        }

        final int requiredSize = SharedMemoryBuffer.requiredSize(width, height);
        if (requiredSize == 0) return 0;
        if (frameBuffer == null
                || frameBuffer.capacity() < requiredSize
                || frameBuffer.frameWidth() != width
                || frameBuffer.frameHeight() != height) {
            if (frameBuffer != null) {
                frameBuffer.close();
            }
            frameBuffer = new SharedMemoryBuffer(requiredSize);
            if (!frameBuffer.initHeader(width, height)) {
                frameBuffer = null;
                return 0;
            }
            attachFrameBufferLocked();
            lastSeq = 0;
        }
        if (frameBuffer == null) return 0;

        final int seq = lastSeq + 1;
        // SLAM 完成 seq - 2 后，目标缓冲槽才可复用。
        if (frameBuffer.readSlamDoneSeq() < seq - 2) {
            return 0;
        }
        return seq;
    }

    // 持 frameLock：写入帧序号并以单向 Binder 投递，不阻塞调用线程。
    private boolean commitFrameLocked(int seq, int bufferIndex, int width, int height, long captureTimeNs) {
        final ISlamService s = service;
        if (s == null) return false;
        frameBuffer.writeUiWriteSeq(seq);
        lastSeq = seq;
        try {
            if (timedPose) {
                s.processTimedFrame(seq, bufferIndex, width, height, captureTimeNs, mountDegrees, frontFacing);
            } else {
                s.processFrame(seq, bufferIndex, width, height);
            }
            return true;
        } catch (RemoteException e) {
            Log.e(TAG, "投递帧失败: " + e.getMessage());
            return false;
        }
    }

    // 持 frameLock：把共享内存 fd 一次性交给 SLAM 进程。
    private void attachFrameBufferLocked() {
        final ISlamService s = service;
        if (s == null || frameBuffer == null) return;
        final ParcelFileDescriptor pfd = frameBuffer.getParcelFileDescriptor();
        if (pfd == null) return;
        try {
            if (!s.attachFrameBuffer(pfd, frameBuffer.capacity())) {
                attachPending = true;
                Log.e(TAG, "SLAM 进程映射共享内存失败，将在下一帧重试");
            }
        } catch (RemoteException e) {
            Log.e(TAG, "映射共享内存失败: " + e.getMessage());
        }
    }
}