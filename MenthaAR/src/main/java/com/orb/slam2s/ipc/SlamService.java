/**
 * Copyright (C) 2026 Olsc <OlscStudio@outlook.com>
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
package com.orb.slam2s.ipc;

import android.app.Service;
import android.content.Intent;
import android.os.IBinder;
import android.os.ParcelFileDescriptor;
import android.util.Log;

import com.orb.slam2s.sensors.OrientationSensor;
import com.orb.slam2s.sensors.PoseFusion;
import com.orb.slam2s.slamar.NativeHelper;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.concurrent.Callable;
import java.util.concurrent.CancellationException;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.FutureTask;

// SLAM 独立后台服务：在独立高优先级线程中执行单目特征提取与位姿跟踪
// 姿态辅助融合也在本进程完成，App 只通过共享内存读取最终 AR 位姿
@SuppressWarnings("unused")
public class SlamService extends Service {
    private static final String TAG = "SlamService";

    private NativeHelper nativeHelper;

    // 姿态辅助：传感器读取与位姿融合均在服务进程内完成
    private final PoseFusion poseFusion = new PoseFusion();
    private OrientationSensor orientationSensor;
    private volatile boolean assistEnabled;
    private final float[] rawPose = new float[48];
    private final int[] poseInfo = new int[3];
    private int publishedPoseSeq;
    private final float[] renderRotation = new float[16];
    private final float[] sensorRotation = new float[16];
    // 平面检测的重力方向缓存(设备系与相机系)，仅在 SLAM 处理线程使用
    private final float[] gravityUpDevice = new float[3];
    private final float[] gravityUpCamera = new float[3];
    private final float[] fusedModel = new float[16];
    private final float[] fusedView = new float[16];
    private final float[] fusedProj = new float[16];

    // 专用 SLAM 处理线程
    private Thread slamThread;
    private final Object queueLock = new Object();
    private final java.util.ArrayDeque<Runnable> taskQueue = new java.util.ArrayDeque<>();
    private volatile boolean running = false;

    // 帧共享内存(仅持有 fd，native 层 mmap 后直接读写 header/帧/点云)
    private ParcelFileDescriptor framePfd;

    // 引擎资源目录：位于服务所在 APK 的私有目录
    private File getResourceDir() {
        final File dir = new File(getFilesDir(), "MenthaAR");
        if (!dir.exists() && !dir.mkdirs()) {
            Log.w(TAG, "无法创建资源目录: " + dir.getAbsolutePath());
        }
        return dir;
    }

    // 地图描述符在缓存目录中转换为原生引擎读写的文件路径。
    private File getTransferDir() {
        final File dir = new File(getCacheDir(), "map_xfer");
        if (!dir.exists() && !dir.mkdirs()) {
            Log.w(TAG, "无法创建地图中转目录: " + dir.getAbsolutePath());
        }
        return dir;
    }

    private static void copyToPfd(File src, ParcelFileDescriptor dst) throws IOException {
        if (dst == null) return;
        try (InputStream in = new FileInputStream(src);
             OutputStream out = new ParcelFileDescriptor.AutoCloseOutputStream(dst.dup())) {
            copyStream(in, out);
        }
    }

    private static void copyFromPfd(ParcelFileDescriptor src, File dst) throws IOException {
        try (InputStream in = new ParcelFileDescriptor.AutoCloseInputStream(src.dup());
             OutputStream out = new FileOutputStream(dst)) {
            copyStream(in, out);
        }
    }

    private static void copyStream(InputStream in, OutputStream out) throws IOException {
        final byte[] buf = new byte[64 * 1024];
        int n;
        while ((n = in.read(buf)) > 0) out.write(buf, 0, n);
        out.flush();
    }

    private static void closeQuietly(ParcelFileDescriptor pfd) {
        if (pfd == null) return;
        try {
            pfd.close();
        } catch (IOException ignored) {
            // 对端已关闭
        }
    }

    private FutureTask<Boolean> queueMapTask(ParcelFileDescriptor map, ParcelFileDescriptor arInfo,
                                             Callable<Boolean> operation) {
        FutureTask<Boolean> task = new FutureTask<Boolean>(() -> {
            try {
                return operation.call();
            } catch (Exception e) {
                Log.e(TAG, "地图操作失败", e);
                return false;
            }
        }) {
            @Override
            protected void done() {
                closeQuietly(map);
                closeQuietly(arInfo);
            }
        };
        if (!postTask(task)) task.cancel(false);
        return task;
    }

    private static boolean awaitMapTask(FutureTask<Boolean> task) {
        try {
            return task.get();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        } catch (ExecutionException | CancellationException e) {
            Log.w(TAG, "地图操作未完成", e);
            return false;
        }
    }

    private static void deleteTransferFile(File file) {
        if (!file.delete() && file.exists()) Log.w(TAG, "无法删除地图中转文件: " + file);
    }

    private FutureTask<Boolean> queueMapSave(ParcelFileDescriptor mapOut, ParcelFileDescriptor arInfoOut) {
        return queueMapTask(mapOut, arInfoOut, () -> {
            if (nativeHelper == null || mapOut == null) return false;
            final File tmp = File.createTempFile("save-", ".bin", getTransferDir());
            final File tmpInfo = new File(tmp.getPath() + ".arinfo");
            try {
                if (!nativeHelper.saveMap(tmp.getAbsolutePath())) return false;
                copyToPfd(tmp, mapOut);
                copyToPfd(tmpInfo, arInfoOut);
                return true;
            } finally {
                deleteTransferFile(tmp);
                deleteTransferFile(tmpInfo);
            }
        });
    }

    private FutureTask<Boolean> queueMapLoad(ParcelFileDescriptor mapIn, ParcelFileDescriptor arInfoIn,
                                             int mapId, boolean append) {
        return queueMapTask(mapIn, arInfoIn, () -> {
            if (nativeHelper == null || mapIn == null) return false;
            final File tmp = File.createTempFile("load-", ".bin", getTransferDir());
            final File tmpInfo = new File(tmp.getPath() + ".arinfo");
            try {
                copyFromPfd(mapIn, tmp);
                if (arInfoIn != null) copyFromPfd(arInfoIn, tmpInfo);
                if (!nativeHelper.loadMapWithId(tmp.getAbsolutePath(), mapId, append)) return false;
                if (!append) poseFusion.resetAlignment();
                return true;
            } finally {
                deleteTransferFile(tmp);
                deleteTransferFile(tmpInfo);
            }
        });
    }

    private final ISlamService.Stub binder = new ISlamService.Stub() {
        @Override
        public void initSLAM() {
            // 资源目录由服务自管：服务可能在独立 APK 中，无法访问调用方的私有目录
            final String resDir = getResourceDir().getAbsolutePath();
            // oneway 投递到处理线程执行，耗时加载不阻塞 binder 线程
            postTask(() -> {
                try {
                    Log.d(TAG, "[:slam_process] 初始化 SLAM 资源目录: " + resDir);
                    if (nativeHelper == null) {
                        nativeHelper = new NativeHelper();
                    }
                    nativeHelper.initSLAM(resDir);
                } catch (Exception e) {
                    Log.e(TAG, "[:slam_process] 初始化失败: " + e.getMessage(), e);
                }
            });
        }

        @Override
        public boolean attachFrameBuffer(ParcelFileDescriptor pfd, int size) {
            if (pfd == null) return false;
            // 和帧处理、姿态发布共用队列，旧映射上的任务先完成再换缓冲。
            FutureTask<Boolean> attach = new FutureTask<Boolean>(() -> {
                if (nativeHelper == null || size <= 0 ||
                        !nativeHelper.attachFrameBuffer(pfd.getFd(), size)) return false;
                synchronized (poseFusion) {
                    publishedPoseSeq = 0;
                }
                closeQuietly(framePfd);
                framePfd = pfd;
                return true;
            });
            if (!postTask(attach)) attach.cancel(false);
            boolean interrupted = false;
            try {
                for (;;) {
                    try {
                        if (attach.get()) return true;
                        break;
                    } catch (InterruptedException e) {
                        interrupted = true;
                    }
                }
            } catch (ExecutionException | CancellationException e) {
                Log.w(TAG, "共享缓冲绑定失败", e);
            } finally {
                if (interrupted) Thread.currentThread().interrupt();
            }
            closeQuietly(pfd);
            return false;
        }

        @Override
        public void processFrame(int seq, int bufIndex, int width, int height) {
            if (nativeHelper == null || width <= 0 || height <= 0) return;
            final long received = android.os.SystemClock.elapsedRealtimeNanos();
            postTask(() -> processFrameInternal(seq, bufIndex, width, height, received));
        }

        @Override
        public int getPoseProtocolVersion() { return 1; }

        @Override
        public void processTimedFrame(int seq, int bufIndex, int width, int height,
                                      long captureTimeNs, int mountDegrees, boolean frontFacing) {
            postTask(() -> {
                poseFusion.setCameraMount(mountDegrees, frontFacing);
                processFrameInternal(seq, bufIndex, width, height, captureTimeNs);
            });
        }

        @Override
        public boolean readHoldView(int seq, long targetTimeNs, float[] view) {
            synchronized (poseFusion) {
                if (view == null || view.length != 16 || publishedPoseSeq != seq || !assistEnabled) return false;
                OrientationSensor sensor = orientationSensor;
                return sensor != null && sensor.copyRotationAt(targetTimeNs, renderRotation)
                        && poseFusion.updateHoldView(renderRotation, view);
            }
        }

        @Override
        public void detectPlane() {
            // 入队到处理线程，与帧处理串行执行（native 调用不可并发）。
            postTask(SlamService.this::doDetectPlane);
        }

        @Override
        public void setPointCloudDisplay(boolean enable) {
            if (nativeHelper != null) {
                nativeHelper.setPointCloudDisplay(enable);
            }
        }

        @Override
        public boolean isPointCloudDisplayEnabled() {
            return nativeHelper != null && nativeHelper.isPointCloudDisplayEnabled();
        }

        @Override
        public void saveMap(final ParcelFileDescriptor mapOut, final ParcelFileDescriptor arInfoOut) {
            queueMapSave(mapOut, arInfoOut);
        }

        @Override
        public void loadMapWithId(final ParcelFileDescriptor mapIn, final ParcelFileDescriptor arInfoIn,
                                  final int mapId, final boolean append) {
            queueMapLoad(mapIn, arInfoIn, mapId, append);
        }

        @Override
        public int getMapProtocolVersion() {
            return 1;
        }

        @Override
        public boolean saveMapAndWait(ParcelFileDescriptor mapOut, ParcelFileDescriptor arInfoOut) {
            return awaitMapTask(queueMapSave(mapOut, arInfoOut));
        }

        @Override
        public boolean loadMapAndWait(ParcelFileDescriptor mapIn, ParcelFileDescriptor arInfoIn,
                                      int mapId, boolean append) {
            return awaitMapTask(queueMapLoad(mapIn, arInfoIn, mapId, append));
        }

        @Override
        public int[] getMapStats() {
            // 遍历关键帧与地图点耗时，返回缓存快照并由处理线程异步刷新
            requestMapStatsRefresh();
            synchronized (statsLock) {
                return cachedMapStats.clone();
            }
        }

        @Override
        public void updateArObjectScale(float scaleFactor) {
            if (nativeHelper != null) {
                nativeHelper.updateArObjectScale(scaleFactor);
            }
        }

        @Override
        public void set3DofAssistEnabled(boolean enable) {
            postTask(() -> apply3DofEnabled(enable));
        }

        @Override
        public void setSensorReverse(boolean reversed) {
            poseFusion.setSensorReverse(reversed);
        }

        @Override
        public void setCameraImageRotation(int degrees) {
            poseFusion.setCameraMount(degrees, false);
        }

        @Override
        public int getSensorDof() {
            final OrientationSensor sensor = ensureSensor();
            return sensor != null ? sensor.getRotationDof() : 0;
        }
    };

    // 地图规模快照：只在 SLAM 处理线程上写，binder 线程只读
    private final Object statsLock = new Object();
    private final int[] cachedMapStats = new int[3];
    private boolean statsRefreshPending;

    private void requestMapStatsRefresh() {
        synchronized (statsLock) {
            if (statsRefreshPending) return;
            statsRefreshPending = true;
        }
        final boolean queued = postTask(() -> {
            try {
                final int[] stats = nativeHelper != null ? nativeHelper.getMapStats() : null;
                if (stats != null && stats.length >= 3) {
                    synchronized (statsLock) {
                        System.arraycopy(stats, 0, cachedMapStats, 0, 3);
                    }
                }
            } catch (Throwable t) {
                Log.w(TAG, "刷新地图统计失败: " + t.getMessage());
            } finally {
                synchronized (statsLock) {
                    statsRefreshPending = false;
                }
            }
        });
        if (!queued) {
            synchronized (statsLock) {
                statsRefreshPending = false;
            }
        }
    }

    // 开启与关闭姿态辅助：开关传感器监听并同步融合器状态
    private void apply3DofEnabled(boolean enabled) {
        // 幂等：重连/重复下发配置时不重复重启传感器（重启会重置姿态基准）
        if (assistEnabled == enabled) return;

        if (enabled) {
            final OrientationSensor sensor = ensureSensor();
            if (sensor == null) {
                Log.w(TAG, "无可用姿态传感器，姿态辅助不可用");
                poseFusion.setEnabled(false);
                return;
            }
            sensor.start(this);
            assistEnabled = sensor.getRotationDof() > 0;
            poseFusion.setEnabled(assistEnabled);
            // 传感器重启会重置姿态基准，旧冻结偏移必须丢弃，否则首帧会出现可见偏移
            poseFusion.resetAlignment();
        } else {
            assistEnabled = false;
            poseFusion.setEnabled(false);
            if (orientationSensor != null) {
                orientationSensor.stop();
            }
        }
    }

    // 懒创建传感器，首次调用时探测可用姿态来源；binder 线程与处理线程都可能进来，必须串行化
    private synchronized OrientationSensor ensureSensor() {
        if (orientationSensor == null) {
            orientationSensor = new OrientationSensor();
            final OrientationSensor.Mode mode = orientationSensor.detectMode(this);
            Log.i(TAG, "姿态来源: " + mode + "，自由度: " + orientationSensor.getRotationDof());
        }
        return orientationSensor.getRotationDof() > 0 ? orientationSensor : null;
    }

    private boolean postTask(Runnable r) {
        synchronized (queueLock) {
            if (!running) return false;
            taskQueue.add(r);
            queueLock.notifyAll();
            return true;
        }
    }

    private void startSlamThread() {
        if (running) return;
        running = true;
        slamThread = new Thread(() -> {
            // 将 SLAM 处理线程设为紧急音频优先级。
            android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_URGENT_AUDIO);
            while (running) {
                Runnable r;
                synchronized (queueLock) {
                    while (taskQueue.isEmpty() && running) {
                        try {
                            queueLock.wait();
                        } catch (InterruptedException e) {
                            Thread.currentThread().interrupt();
                            return;
                        }
                    }
                    if (!running) break;
                    r = taskQueue.poll();
                }
                try {
                    if (r != null) r.run();
                } catch (Throwable t) {
                    Log.e(TAG, "处理任务异常: " + t.getMessage(), t);
                }
            }
        }, "SlamFrameHandler");
        slamThread.start();
    }

    private void stopSlamThread() {
        running = false;
        synchronized (queueLock) {
            queueLock.notifyAll();
        }
        if (slamThread != null) {
            // 等待处理线程退出后再释放引擎和共享映射。
            boolean interrupted = false;
            while (true) {
                try {
                    slamThread.join();
                    break;
                } catch (InterruptedException e) {
                    interrupted = true;
                }
            }
            if (interrupted) Thread.currentThread().interrupt();
            slamThread = null;
        }
        synchronized (queueLock) {
            for (Runnable task : taskQueue) {
                if (task instanceof FutureTask<?>) ((FutureTask<?>) task).cancel(false);
            }
            taskQueue.clear();
        }
    }

    private void processFrameInternal(int seq, int bufIndex, int w, int h, long captureTimeNs) {
        if (framePfd == null || nativeHelper == null) return;
        boolean processed = false;
        try {
            // 原生引擎处理图像，再由发布阶段写入最终位姿和完成序号。
            nativeHelper.processFrameSharedMem(bufIndex, seq, w, h);
            processed = true;
            synchronized (poseFusion) {
                publishArPose(captureTimeNs);
                publishedPoseSeq = seq;
            }
        } catch (Exception e) {
            Log.e(TAG, "处理共享内存帧异常: " + e.getMessage());
            // 融合结果发布失败时回退到原始位姿，推进完成序号。
            if (processed) {
                try { nativeHelper.publishRawArPose(); } catch (Exception ignored) {}
            }
        }
    }

    // 读取原始位姿并融合后发布；融合关闭或不可用时直接发布原始位姿
    private void publishArPose(long captureTimeNs) {
        if (!poseFusion.isEnabled() || nativeHelper == null || !nativeHelper.getArPose(rawPose, poseInfo)) {
            if (nativeHelper != null) nativeHelper.publishRawArPose();
            return;
        }
        final boolean sensorReady = orientationSensor != null
                && orientationSensor.copyRotationAt(captureTimeNs, sensorRotation);
        final boolean draw = poseFusion.fuse(poseInfo[1] != 0, poseInfo[0], poseInfo[2], rawPose,
                sensorReady ? sensorRotation : null, sensorReady,
                fusedModel, fusedView, fusedProj);
        nativeHelper.publishArPose(fusedModel, fusedView, fusedProj, draw);
    }

    private void doDetectPlane() {
        if (nativeHelper == null) return;
        try {
            // 把设备重力方向换算到相机系后下发，让平面检测按水平面优先；传感器未开启或无读数时回退纯视觉
            final float[] up = gravityUpDevice;
            final float[] upCam = gravityUpCamera;
            boolean hasUp = false;
            final OrientationSensor sensor = orientationSensor;
            if (assistEnabled && sensor != null && sensor.copyGravityUp(up)) {
                poseFusion.deviceToCamera(up, upCam);
                hasUp = true;
            }
            nativeHelper.setGravityHint(upCam[0], upCam[1], upCam[2], hasUp);
            // MVP 由 native 写回共享内存，UI 渲染线程直接读取，无需 binder 推送
            nativeHelper.detectPlane();
        } catch (Exception e) {
            Log.e(TAG, "detectPlane 异常: " + e.getMessage());
        }
    }

    @Override
    public void onCreate() {
        super.onCreate();
        Log.d(TAG, "SlamService 创建 (进程: :slam_process)");
        nativeHelper = new NativeHelper();
        startSlamThread();
    }

    @Override
    public IBinder onBind(Intent intent) {
        Log.d(TAG, "SlamService onBind 被绑定");
        return binder;
    }

    @Override
    public void onDestroy() {
        super.onDestroy();
        Log.d(TAG, "SlamService onDestroy: 停止处理线程并释放 SLAM 系统");
        stopSlamThread();
        if (orientationSensor != null) {
            orientationSensor.stop();
            orientationSensor = null;
        }
        // 服务销毁依次执行停帧处理、shutdownSLAM、detach 共享内存，确保常驻线程全部释放。
        if (nativeHelper != null) {
            nativeHelper.shutdownSLAM();
            nativeHelper.detachFrameBuffer();
        }
        if (framePfd != null) {
            try {
                framePfd.close();
            } catch (Exception ignored) {}
            framePfd = null;
        }
    }
}