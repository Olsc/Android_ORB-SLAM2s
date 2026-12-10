/*
 * Copyright (C) 2026 Olsc <OlscStudio@outlook.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.orb.slam2s.camera;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.PixelFormat;
import android.hardware.camera2.CameraManager;
import android.hardware.display.DisplayManager;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Handler;
import android.os.Looper;
import android.util.AttributeSet;
import android.util.Log;
import android.util.Size;
import android.view.Display;
import android.view.Surface;
import android.view.SurfaceHolder;
import android.view.View;

import androidx.annotation.NonNull;
import androidx.annotation.OptIn;
import androidx.camera.camera2.interop.Camera2CameraInfo;
import androidx.camera.camera2.interop.ExperimentalCamera2Interop;
import androidx.camera.core.Camera;
import androidx.camera.core.CameraInfo;
import androidx.camera.core.CameraSelector;
import androidx.camera.core.FocusMeteringAction;
import androidx.camera.core.ImageAnalysis;
import androidx.camera.core.ImageProxy;
import androidx.camera.core.MeteringPoint;
import androidx.camera.core.MeteringPointFactory;
import androidx.camera.core.SurfaceOrientedMeteringPointFactory;
import androidx.camera.lifecycle.ProcessCameraProvider;
import androidx.core.content.ContextCompat;
import androidx.lifecycle.LifecycleOwner;

import com.google.common.util.concurrent.ListenableFuture;
import com.orb.slam2s.ipc.MenthaAR;
import com.orb.slam2s.graphics.AspectGLSurfaceView;
import com.orb.slam2s.graphics.DisplayCorrection;
import com.orb.slam2s.graphics.GLPassThroughRenderer;
import com.orb.slam2s.graphics.GLPointCloudRenderer;
import com.orb.slam2s.graphics.GLUtils;

import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

// 相机预览与图像流摄取视图(基于 CameraX 采集、双缓冲灰度转换、IPC 帧推送与 OpenGL 视图呈现)
// 由布局 XML 反射实例化，构造函数不会在源码中直接调用
@SuppressWarnings("unused")
public class CameraPreviewView extends AspectGLSurfaceView {

    private static final String TAG = "CameraPreviewView";

    private static final int STATE_STOPPED = 0;
    private static final int STATE_STARTED = 1;

    private int mState = STATE_STOPPED;
    private boolean mSurfaceExist;
    private boolean mEnabled;
    private final Object mSyncLock = new Object();

    private int mFrameWidth;
    private int mFrameHeight;
    private Bitmap mCacheBitmap;
    private long bitmapTimeNs;
    private DisplayCorrection bitmapCorrection;
    private DisplayCorrection uploadedCorrection;
    // 只在相机分析线程访问。
    private Camera timestampCamera;
    private boolean realtimeTimestamps;
    private boolean sentFrontFacing;
    private int mImageTextureId;
    private volatile boolean mRendererSet = false; // setRenderer 后才能 requestRender
    private int mImageTextureW, mImageTextureH; // 当前纹理尺寸，与预览位图不一致时重建

    private ProcessCameraProvider mCameraProvider;
    private volatile Camera mCameraX;
    private ImageAnalysis mImageAnalysis;
    private ExecutorService mAnalyzerExecutor;
    private ExecutorService mIpcSendExecutor;

    private int mCameraCount = -1;
    private List<CameraInfo> mAvailableCameraInfos = new ArrayList<>();
    private int mCurrentCameraIndex = -1;

    private byte[][] mYuvSendBuffers; // 灰度帧发送双缓冲
    private byte[][] mRgbaBuffers;    // 相机 RGBA 帧双缓冲
    private int mSendPing;            // 当前发送缓冲索引 (0/1)
    private int[] mCachePixels;       // 预览位图像素数组
    private boolean mPortraitFrameWarned;

    // 画面镜像/相机画面开关，仅作用于显示端并持久化，下次启动自动恢复；
    // 送往 SLAM 的灰度帧始终是相机原始像素，因此这些开关不改变地图坐标系与 MenthaAR 输出。
    private volatile boolean mMirrorVertical;
    private volatile boolean mMirrorHorizontal;
    private volatile boolean mCameraPreviewEnabled;
    private static final String PREFS_DISPLAY = "camera_display_settings";
    private static final String PREF_MIRROR_VERTICAL = "mirror_vertical";
    private static final String PREF_MIRROR_HORIZONTAL = "mirror_horizontal";
    // 相机画面开关：关闭时仅停止预览绘制，CameraX 仍持续取帧供 SLAM 使用
    private static final String PREF_CAMERA_PREVIEW = "camera_preview_enabled";

    // 当前生效的显示层矫正(方向 + 镜像)，由相机帧的 rotationDegrees 自动推导
    private volatile DisplayCorrection mDisplayCorrection;
    private volatile DisplayCorrectionListener mDisplayCorrectionListener;

    // 屏幕当前朝向(Surface.ROTATION_*)，由显示监听实时刷新；分析线程每帧读取。
    // 相机原始帧与设备坐标系固定不变，屏幕转动只改变"原始帧到屏幕"的显示矫正，不触碰 SLAM 输入。
    private volatile int mDisplayRotation = Surface.ROTATION_0;
    // 已下发给 SDK 的相机安装角(相机图像相对设备自然方向的旋转，与屏幕朝向无关)，-1 表示尚未下发
    private volatile int mSentMountDegrees = -1;
    private DisplayManager.DisplayListener mDisplayListener;

    private GLPassThroughRenderer mPassThroughRenderer;
    private GLPointCloudRenderer mPointCloudRenderer;

    // 点云读取缓冲；mPointCloudPoints/mPointCloudSeq 为上一次上传到 VBO 的点云（只在 SDK 点云版本号变化时重新读取与上传）
    private final float[] mPointCloudBuffer = new float[MenthaAR.pointCloudCapacity()];
    private int mPointCloudPoints = 0;
    private int mPointCloudSeq = -1;
    private final MenthaAR.Result mSlamResult = new MenthaAR.Result();
    private final float[] mVPMatrix = new float[16];
    private final float[] mDisplayVPMatrix = new float[16];

    private final Context mContext;
    private MenthaAR mMenthaAR;
    private volatile boolean mPendingDetectPlane;
    private final AtomicBoolean mIsIpcProcessing = new AtomicBoolean(false);

    private FrameListener mFrameListener;

    public interface FrameListener {
        void onCameraStarted(int width, int height);
        void onCameraStopped();
        void onCameraFrame();
        default void onCameraUnavailable(int cameraCount) {}
    }

    // 显示层几何(方向/镜像/画面尺寸)变化回调：供 AR 渲染层做同样的矫正
    public interface DisplayCorrectionListener {
        void onDisplayCorrectionChanged(DisplayCorrection correction);
    }

    public static class CameraSwitchResult {
        public static final int STATUS_SUCCESS = 0;
        public static final int STATUS_SINGLE_CAMERA = 1;
        public static final int STATUS_FAILED = 2;

        public final int status;
        public final int lensFacing;
        public final String cameraId;

        public CameraSwitchResult(int status, int lensFacing, String cameraId) {
            this.status = status;
            this.lensFacing = lensFacing;
            this.cameraId = cameraId;
        }
    }

    public CameraPreviewView(Context context) {
        this(context, null);
    }

    public CameraPreviewView(Context context, AttributeSet attrs) {
        super(context, attrs);
        this.mContext = context;
        restoreDisplaySettings();
    }

    // 从本地配置恢复显示开关(构造时执行，早于首帧渲染与相机启动)
    private void restoreDisplaySettings() {
        SharedPreferences prefs = mContext.getSharedPreferences(PREFS_DISPLAY, Context.MODE_PRIVATE);
        mMirrorVertical = prefs.getBoolean(PREF_MIRROR_VERTICAL, false);
        mMirrorHorizontal = prefs.getBoolean(PREF_MIRROR_HORIZONTAL, false);
        mCameraPreviewEnabled = prefs.getBoolean(PREF_CAMERA_PREVIEW, true);
    }

    public void setMenthaAR(MenthaAR client) {
        this.mMenthaAR = client;
    }

    public void setDisplayCorrectionListener(DisplayCorrectionListener listener) {
        this.mDisplayCorrectionListener = listener;
    }

    // 当前生效的显示层矫正；首帧到达前为 null
    public DisplayCorrection getDisplayCorrection() {
        return mDisplayCorrection;
    }

    public void setFrameListener(FrameListener listener) {
        this.mFrameListener = listener;
    }

    // 新相机帧或 SLAM 新结果到达时请求重绘（两个 GL 视图均为 RENDERMODE_WHEN_DIRTY）
    @Override
    public void requestRender() {
        if (mRendererSet) super.requestRender();
    }

    // 设置上下镜像，下一帧生效并持久化；只影响显示端，不改变 SLAM 输入
    public void setMirrorVertical(boolean enabled) {
        mMirrorVertical = enabled;
        mContext.getSharedPreferences(PREFS_DISPLAY, Context.MODE_PRIVATE)
                .edit().putBoolean(PREF_MIRROR_VERTICAL, enabled).apply();
    }

    public boolean isMirrorVertical() {
        return mMirrorVertical;
    }

    // 设置左右镜像，下一帧生效并持久化；只影响显示端，不改变 SLAM 输入
    public void setMirrorHorizontal(boolean enabled) {
        mMirrorHorizontal = enabled;
        mContext.getSharedPreferences(PREFS_DISPLAY, Context.MODE_PRIVATE)
                .edit().putBoolean(PREF_MIRROR_HORIZONTAL, enabled).apply();
    }

    public boolean isMirrorHorizontal() {
        return mMirrorHorizontal;
    }

    // 相机画面开关：关闭后仅停止预览绘制并保持黑屏，状态持久化，采集与 SLAM 帧推送不受影响
    public void setCameraPreviewEnabled(boolean enabled) {
        mCameraPreviewEnabled = enabled;
        if (!enabled && mMenthaAR != null) mMenthaAR.setPreviewTimeNs(0);
        mContext.getSharedPreferences(PREFS_DISPLAY, Context.MODE_PRIVATE)
                .edit().putBoolean(PREF_CAMERA_PREVIEW, enabled).apply();
        requestRender();
    }

    public boolean isCameraPreviewEnabled() {
        return mCameraPreviewEnabled;
    }

    // 按显示方向尺寸准备预览位图(90/270 矫正后长宽互换需重建)，调用前须持有 mSyncLock 防止 GL 线程上传旧位图
    private void ensureCacheBitmap(int width, int height) {
        if (mCacheBitmap != null && !mCacheBitmap.isRecycled()
                && mCacheBitmap.getWidth() == width && mCacheBitmap.getHeight() == height) {
            return;
        }
        Bitmap old = mCacheBitmap;
        mCacheBitmap = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888);
        mCacheBitmap.eraseColor(0xFF000000);
        if (old != null && !old.isRecycled()) {
            old.recycle();
        }
        Log.i(TAG, "预览位图按显示方向重建: " + width + "x" + height);
    }

    // 显示几何(方向/镜像/真实帧尺寸)变化时更新本 View 宽高比并通知 AR 渲染层同步变换
    private void postDisplayCorrection(final DisplayCorrection correction) {
        post(() -> {
            setAspectRatio(correction.displayWidth, correction.displayHeight);
            Log.i(TAG, "显示层矫正生效: " + correction);
            DisplayCorrectionListener listener = mDisplayCorrectionListener;
            if (listener != null) {
                listener.onDisplayCorrectionChanged(correction);
            }
        });
    }

    public void requestPlaneDetection() {
        mPendingDetectPlane = true;
    }

    public void init() {
        setAspectRatio(CameraResolution.width, CameraResolution.height);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        getHolder().setFormat(PixelFormat.TRANSLUCENT);
        setZOrderOnTop(false);

        setRenderer(new CameraRenderer());
        // 按需渲染：新相机帧上传后与 SLAM 结果变化时 requestRender；跳过的 vsync 上画面与上一帧逐像素相同
        setRenderMode(GLSurfaceView.RENDERMODE_WHEN_DIRTY);
        setPreserveEGLContextOnPause(true);
        mRendererSet = true;

        mPassThroughRenderer = new GLPassThroughRenderer(mContext);
    }

    public void enableView() {
        synchronized (mSyncLock) {
            mEnabled = true;
            checkCurrentState();
        }
        requestRender();
    }

    public void disableView() {
        synchronized (mSyncLock) {
            mEnabled = false;
            checkCurrentState();
        }
    }

    private void checkCurrentState() {
        int targetState;
        if (mEnabled && mSurfaceExist && getVisibility() == View.VISIBLE) {
            targetState = STATE_STARTED;
        } else {
            targetState = STATE_STOPPED;
        }

        if (targetState != mState) {
            if (targetState == STATE_STARTED) {
                connectCamera();
            } else {
                disconnectCamera();
                synchronized (mSyncLock) {
                    if (mCacheBitmap != null) {
                        Bitmap bmp = mCacheBitmap;
                        mCacheBitmap = null;
                        if (!bmp.isRecycled()) {
                            bmp.recycle();
                        }
                    }
                }
                if (mFrameListener != null) {
                    mFrameListener.onCameraStopped();
                }
            }
            mState = targetState;
        }
    }

    public static int getDeviceCameraCount(Context context) {
        try {
            CameraManager cm = (CameraManager) context.getSystemService(Context.CAMERA_SERVICE);
            if (cm != null) {
                String[] list = cm.getCameraIdList();
                return list.length;
            }
        } catch (Exception e) {
            Log.e(TAG, "获取设备相机数量异常: " + e.getMessage());
        }
        return 0;
    }

    @SuppressWarnings("unused")
    public int getCameraCount() {
        if (mCameraCount < 0) {
            mCameraCount = getDeviceCameraCount(getContext());
        }
        return mCameraCount;
    }

    private void connectCamera() {
        mCameraCount = getDeviceCameraCount(getContext());
        Log.i(TAG, "自动检测设备相机数量: " + mCameraCount);
        if (mCameraCount == 0) {
            Log.w(TAG, "未检测到设备相机，默认保持黑屏");
            if (mFrameListener != null) {
                mFrameListener.onCameraUnavailable(0);
            }
            return;
        }

        try {
            ListenableFuture<ProcessCameraProvider> future = ProcessCameraProvider.getInstance(getContext());
            future.addListener(() -> {
                try {
                    mCameraProvider = future.get();
                    if (mCameraProvider.getAvailableCameraInfos().isEmpty()) {
                        Log.w(TAG, "CameraProvider 未找到可用相机，默认保持黑屏");
                        if (mFrameListener != null) {
                            mFrameListener.onCameraUnavailable(0);
                        }
                        return;
                    }

                    // 先确定默认相机：采集分辨率与目标旋转按该相机的传感器安装方向换算，使送入 SLAM 的原始帧始终是横向底图，与启动时的屏幕朝向无关
                    final List<CameraInfo> startInfos = mCameraProvider.getAvailableCameraInfos();
                    final Size analysisSize = analysisTargetSize(startInfos.get(pickDefaultCameraIndex(startInfos)));

                    mFrameWidth = analysisSize.getWidth();
                    mFrameHeight = analysisSize.getHeight();
                    mCacheBitmap = Bitmap.createBitmap(mFrameWidth, mFrameHeight, Bitmap.Config.ARGB_8888);
                    mCacheBitmap.eraseColor(0xFF000000);

                    mAnalyzerExecutor = Executors.newSingleThreadExecutor();
                    mIpcSendExecutor = Executors.newSingleThreadExecutor();

                    ImageAnalysis.Builder builder = new ImageAnalysis.Builder()
                            .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                            .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                            .setTargetRotation(Surface.ROTATION_0)
                            .setTargetResolution(analysisSize);

                    mImageAnalysis = builder.build();
                    mImageAnalysis.setAnalyzer(mAnalyzerExecutor, new ImageAnalysis.Analyzer() {
                        @Override
                        public void analyze(@NonNull ImageProxy image) {
                            if (mAnalyzerExecutor == null || mAnalyzerExecutor.isShutdown()) {
                                image.close();
                                return;
                            }
                            try {
                                final long captureTimeNs = captureTimeNs(image);
                                int w = image.getWidth();
                                int h = image.getHeight();
                                ImageProxy.PlaneProxy[] planes = image.getPlanes();
                                if (planes.length == 0) {
                                    image.close();
                                    return;
                                }

                                ImageProxy.PlaneProxy rgbaPlane = planes[0];
                                ByteBuffer buf = rgbaPlane.getBuffer();

                                int rowStride = rgbaPlane.getRowStride();

                                // SLAM 内参按横向底图标定，出现竖向帧时提示，便于定位异常机型
                                if (w < h && !mPortraitFrameWarned) {
                                    mPortraitFrameWarned = true;
                                    Log.w(TAG, "相机帧为竖向尺寸 " + w + "x" + h + "，SLAM 内参按横向标定，跟踪可能异常");
                                }

                                // 上报真实帧尺寸：CameraX 解析出的分辨率可能与期望值不同
                                if (w != mFrameWidth || h != mFrameHeight) {
                                    mFrameWidth = w;
                                    mFrameHeight = h;
                                    if (mFrameListener != null) {
                                        mFrameListener.onCameraStarted(w, h);
                                    }
                                }

                                // 方向取自相机帧的 rotationDegrees，镜像取自用户开关
                                final int imageRotation = image.getImageInfo().getRotationDegrees();
                                final int rotationDegrees = sensorRotationDegrees(mDisplayRotation, imageRotation);
                                reportMountRotation(sensorRotationDegrees(Surface.ROTATION_0, imageRotation));
                                DisplayCorrection correction = mDisplayCorrection;
                                if (correction == null
                                        || correction.rawWidth != w || correction.rawHeight != h
                                        || correction.rotationDegrees != DisplayCorrection.normalizeRotation(rotationDegrees)
                                        || correction.mirrorH != mMirrorHorizontal
                                        || correction.mirrorV != mMirrorVertical) {
                                    correction = DisplayCorrection.create(w, h, rotationDegrees,
                                            mMirrorHorizontal, mMirrorVertical);
                                    mDisplayCorrection = correction;
                                    if (!mCameraPreviewEnabled) postDisplayCorrection(correction);
                                }

                                // 先申请帧槽位，连接状态、配置下发与背压检查在此完成，只有被接收的帧才需要计算灰度。
                                // 用 isConnected() 判断：未连上服务时拿不到槽位。
                                final boolean ipcReady = mMenthaAR != null && mMenthaAR.isConnected();
                                MenthaAR.Frame frame = null;
                                boolean ipcTaken = false;
                                if (ipcReady && FrameConverter.isAvailable() && mIsIpcProcessing.compareAndSet(false, true)) {
                                    ipcTaken = true;
                                    frame = mMenthaAR.beginFrame(w, h);
                                    if (frame == null) {
                                        // SLAM 处理落后：本帧只更新预览，不送 SLAM
                                        mIsIpcProcessing.set(false);
                                        ipcTaken = false;
                                    }
                                }

                                boolean converted = false;
                                if (FrameConverter.isAvailable()) {
                                    // 单次遍历：灰度直接写进共享内存槽位，ARGB 直接写进预览位图（像素与 Java 路径逐位相同）
                                    synchronized (mSyncLock) {
                                        ensureCacheBitmap(correction.displayWidth, correction.displayHeight);
                                        // 预览关闭时不做 ARGB 转换与纹理上传（预览层本就不绘制，灰度输出不受影响）
                                        final boolean previewVisible = mCameraPreviewEnabled
                                                && mCacheBitmap != null && !mCacheBitmap.isRecycled();
                                        converted = FrameConverter.convert(buf, rowStride, w, h,
                                                frame != null ? frame.gray : null,
                                                previewVisible ? mCacheBitmap : null, correction);
                                        if (converted && previewVisible) {
                                            bitmapTimeNs = captureTimeNs;
                                            bitmapCorrection = correction;
                                            queueEvent(() -> {
                                                synchronized (mSyncLock) {
                                                    if (mSurfaceExist && mCacheBitmap != null && !mCacheBitmap.isRecycled()) {
                                                        uploadPreviewTexture(mCacheBitmap);
                                                    }
                                                }
                                            });
                                        }
                                    }
                                    if (converted) {
                                        requestRender();
                                    }
                                }

                                if (converted) {
                                    if (frame != null) {
                                        final MenthaAR.Frame pending = frame;
                                        if (mIpcSendExecutor != null && !mIpcSendExecutor.isShutdown()) {
                                            mIpcSendExecutor.execute(() -> {
                                                try {
                                                    mMenthaAR.submitFrame(pending, captureTimeNs);
                                                    if (mPendingDetectPlane) {
                                                        mPendingDetectPlane = false;
                                                        mMenthaAR.detectPlane();
                                                    }
                                                } catch (Exception e) {
                                                    Log.e(TAG, "异步投递帧异常: " + e.getMessage());
                                                } finally {
                                                    mIsIpcProcessing.set(false);
                                                }
                                            });
                                        } else {
                                            mIsIpcProcessing.set(false);
                                        }
                                    }
                                } else {
                                    // native 转换不可用（或本帧失败）：走原 Java 路径；已取的槽位作废
                                    if (ipcTaken) {
                                        mIsIpcProcessing.set(false);
                                    }
                                    analyzeJavaPath(buf, rowStride, w, h, correction, ipcReady, captureTimeNs);
                                }

                                if (mFrameListener != null) {
                                    mFrameListener.onCameraFrame();
                                }

                                image.close();
                            } catch (Throwable e) {
                                Log.e(TAG, "相机帧分析异常: " + e.getMessage());
                                try {
                                    image.close();
                                } catch (Exception ignored) {}
                            }
                        }
                    });

                    mAvailableCameraInfos = new ArrayList<>(mCameraProvider.getAvailableCameraInfos());
                    if (mAvailableCameraInfos.isEmpty()) {
                        Log.w(TAG, "CameraProvider 未找到可用相机，保持黑屏");
                        if (mFrameListener != null) {
                            mFrameListener.onCameraUnavailable(0);
                        }
                        return;
                    }

                    final int targetIndex = pickDefaultCameraIndex(mAvailableCameraInfos);

                    mCurrentCameraIndex = targetIndex;
                    CameraSelector selector = mAvailableCameraInfos.get(mCurrentCameraIndex).getCameraSelector();

                    mCameraProvider.unbindAll();
                    mCameraX = mCameraProvider.bindToLifecycle((LifecycleOwner) getContext(), selector, mImageAnalysis);
                    if (mFrameListener != null) {
                        mFrameListener.onCameraStarted(mFrameWidth, mFrameHeight);
                    }
                } catch (Exception e) {
                    Log.e(TAG, "CameraX 初始化失败: " + e.getMessage());
                    if (mFrameListener != null) {
                        mFrameListener.onCameraUnavailable(0);
                    }
                }
            }, ContextCompat.getMainExecutor(getContext()));
        } catch (Exception ex) {
            Log.e(TAG, "初始化 CameraX 异常: " + ex.getMessage());
            if (mFrameListener != null) {
                mFrameListener.onCameraUnavailable(0);
            }
        }
    }

    private void disconnectCamera() {
        if (mCameraProvider != null) {
            final ProcessCameraProvider provider = mCameraProvider;
            new Handler(Looper.getMainLooper()).post(() -> {
                try {
                    provider.unbindAll();
                } catch (Exception e) {
                    Log.e(TAG, "unbindAll error: " + e.getMessage());
                }
            });
        }
        if (mAnalyzerExecutor != null) {
            mAnalyzerExecutor.shutdown();
            mAnalyzerExecutor = null;
        }
        if (mIpcSendExecutor != null) {
            mIpcSendExecutor.shutdown();
            mIpcSendExecutor = null;
        }
    }

    // 默认优先后摄，其次前摄，最后第 0 个
    private static int pickDefaultCameraIndex(List<CameraInfo> infos) {
        for (int i = 0; i < infos.size(); i++) {
            if (infos.get(i).getLensFacing() == CameraSelector.LENS_FACING_BACK) return i;
        }
        for (int i = 0; i < infos.size(); i++) {
            if (infos.get(i).getLensFacing() == CameraSelector.LENS_FACING_FRONT) return i;
        }
        return 0;
    }

    // 采集目标尺寸：CameraX 按目标旋转解释尺寸方向，选择使传感器缓冲为横向(长边为宽)的写法
    private static Size analysisTargetSize(CameraInfo info) {
        final int w = Math.min(CameraResolution.width, CameraResolution.height);
        final int h = Math.max(CameraResolution.width, CameraResolution.height);
        final int rel;
        try {
            rel = info.getSensorRotationDegrees(Surface.ROTATION_0);
        } catch (Throwable t) {
            return new Size(w, h);
        }
        return (rel == 90 || rel == 270) ? new Size(w, h) : new Size(h, w);
    }

    @OptIn(markerClass = ExperimentalCamera2Interop.class)
    private long captureTimeNs(ImageProxy image) {
        Camera camera = mCameraX;
        if (camera != timestampCamera) {
            timestampCamera = camera;
            Integer source = null;
            if (camera != null) {
                try {
                    source = Camera2CameraInfo.from(camera.getCameraInfo()).getCameraCharacteristic(
                            android.hardware.camera2.CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
                } catch (IllegalArgumentException ignored) {
                    // 非 Camera2 后端使用分析回调到达时刻。
                }
            }
            realtimeTimestamps = source != null && source ==
                    android.hardware.camera2.CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME;
        }
        long timestamp = image.getImageInfo().getTimestamp();
        return realtimeTimestamps && timestamp > 0 ? timestamp : android.os.SystemClock.elapsedRealtimeNanos();
    }

    // 当前相机在给定屏幕朝向下的图像顺时针旋转角；相机未就绪时用帧自带角度兜底
    private int sensorRotationDegrees(int surfaceRotation, int fallback) {
        final Camera camera = mCameraX;
        if (camera == null) return fallback;
        try {
            return camera.getCameraInfo().getSensorRotationDegrees(surfaceRotation);
        } catch (Throwable t) {
            return fallback;
        }
    }

    // 相机安装角变化(首帧、切换相机)时下发一次
    private void reportMountRotation(int mountDegrees) {
        final MenthaAR client = mMenthaAR;
        final Camera camera = mCameraX;
        if (client == null || camera == null) return;
        boolean front = camera.getCameraInfo().getLensFacing() == CameraSelector.LENS_FACING_FRONT;
        if (mountDegrees == mSentMountDegrees && front == sentFrontFacing) return;
        sentFrontFacing = front;
        mSentMountDegrees = mountDegrees;
        client.setCameraMount(mountDegrees, front);
    }

    private int readDisplayRotation() {
        Display display = getDisplay();
        if (display == null) {
            final DisplayManager dm = (DisplayManager) mContext.getSystemService(Context.DISPLAY_SERVICE);
            if (dm != null) display = dm.getDisplay(Display.DEFAULT_DISPLAY);
        }
        return display != null ? display.getRotation() : Surface.ROTATION_0;
    }

    // 屏幕转动时立刻按最近一帧的尺寸重建显示矫正并通知 AR 层，不必等下一帧相机数据
    private void onDisplayRotationChanged() {
        final int rotation = readDisplayRotation();
        if (rotation == mDisplayRotation) return;
        mDisplayRotation = rotation;
        final DisplayCorrection old = mDisplayCorrection;
        if (old == null) return;
        final int degrees = sensorRotationDegrees(rotation, old.rotationDegrees);
        if (DisplayCorrection.normalizeRotation(degrees) == old.rotationDegrees) return;
        final DisplayCorrection fresh = DisplayCorrection.create(old.rawWidth, old.rawHeight, degrees,
                mMirrorHorizontal, mMirrorVertical);
        mDisplayCorrection = fresh;
        Log.i(TAG, "屏幕朝向变化 -> " + rotation + "，立即应用显示矫正");
        if (!mCameraPreviewEnabled) postDisplayCorrection(fresh);
        requestRender();
    }

    // 布局尺寸在屏幕转动后一定会变化：再读一次朝向，作为显示监听读到旧值时的兜底
    @Override
    protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        post(this::onDisplayRotationChanged);
    }

    @Override
    protected void onAttachedToWindow() {
        super.onAttachedToWindow();
        mDisplayRotation = readDisplayRotation();
        final DisplayManager dm = (DisplayManager) mContext.getSystemService(Context.DISPLAY_SERVICE);
        if (dm != null && mDisplayListener == null) {
            mDisplayListener = new DisplayManager.DisplayListener() {
                @Override public void onDisplayAdded(int displayId) {}
                @Override public void onDisplayRemoved(int displayId) {}
                @Override public void onDisplayChanged(int displayId) {
                    onDisplayRotationChanged();
                }
            };
            dm.registerDisplayListener(mDisplayListener, new Handler(Looper.getMainLooper()));
        }
    }

    @Override
    protected void onDetachedFromWindow() {
        final DisplayManager dm = (DisplayManager) mContext.getSystemService(Context.DISPLAY_SERVICE);
        if (dm != null && mDisplayListener != null) {
            dm.unregisterDisplayListener(mDisplayListener);
            mDisplayListener = null;
        }
        super.onDetachedFromWindow();
    }

    public void autoFocusCenter() {
        try {
            if (mCameraX == null) return;
            MeteringPointFactory factory = new SurfaceOrientedMeteringPointFactory(getWidth(), getHeight());
            MeteringPoint point = factory.createPoint(getWidth() / 2f, getHeight() / 2f);
            FocusMeteringAction action = new FocusMeteringAction.Builder(point)
                    .setAutoCancelDuration(3, TimeUnit.SECONDS)
                    .build();
            mCameraX.getCameraControl().startFocusAndMetering(action);
        } catch (Exception e) {
            Log.e(TAG, "居中自动对焦错误: " + e.getMessage());
        }
    }

    public List<CameraInfo> getAvailableCameraInfos() {
        if (mCameraProvider != null) {
            mAvailableCameraInfos = new ArrayList<>(mCameraProvider.getAvailableCameraInfos());
        }
        return mAvailableCameraInfos;
    }

    public int getCurrentCameraIndex() {
        return mCurrentCameraIndex;
    }

    public CameraSwitchResult switchCamera() {
        if (mCameraProvider == null || mState != STATE_STARTED) {
            Log.w(TAG, "相机未启动或 Provider 为空，无法切换");
            return new CameraSwitchResult(CameraSwitchResult.STATUS_FAILED, -1, null);
        }
        List<CameraInfo> cameras = getAvailableCameraInfos();
        if (cameras.size() <= 1) {
            Log.w(TAG, "设备仅有 " + cameras.size() + " 个可用相机，无法切换");
            return new CameraSwitchResult(CameraSwitchResult.STATUS_SINGLE_CAMERA, -1, null);
        }
        int nextIndex = (mCurrentCameraIndex + 1) % cameras.size();
        return switchCameraTo(nextIndex);
    }

    @OptIn(markerClass = ExperimentalCamera2Interop.class)
    public CameraSwitchResult switchCameraTo(int targetIndex) {
        if (mCameraProvider == null || mState != STATE_STARTED) {
            return new CameraSwitchResult(CameraSwitchResult.STATUS_FAILED, -1, null);
        }
        List<CameraInfo> cameras = getAvailableCameraInfos();
        if (targetIndex < 0 || targetIndex >= cameras.size()) {
            Log.e(TAG, "目标相机索引越界: " + targetIndex + ", 可用相机数: " + cameras.size());
            return new CameraSwitchResult(CameraSwitchResult.STATUS_FAILED, -1, null);
        }
        CameraInfo targetCamera = cameras.get(targetIndex);
        CameraSelector selector = targetCamera.getCameraSelector();
        try {
            mCameraProvider.unbindAll();
            mCameraX = mCameraProvider.bindToLifecycle((LifecycleOwner) getContext(), selector, mImageAnalysis);
            mCurrentCameraIndex = targetIndex;
            int lensFacing = targetCamera.getLensFacing();
            String camId = String.valueOf(targetIndex);
            try {
                camId = Camera2CameraInfo.from(targetCamera).getCameraId();
            } catch (Throwable ignored) {}
            Log.i(TAG, "成功切换至相机 index=" + targetIndex + ", lensFacing=" + lensFacing + ", id=" + camId);
            return new CameraSwitchResult(CameraSwitchResult.STATUS_SUCCESS, lensFacing, camId);
        } catch (Exception e) {
            Log.e(TAG, "切换相机异常: " + e.getMessage(), e);
            // 尝试恢复原相机
            if (mCurrentCameraIndex >= 0 && mCurrentCameraIndex < cameras.size()) {
                try {
                    mCameraX = mCameraProvider.bindToLifecycle((LifecycleOwner) getContext(),
                            cameras.get(mCurrentCameraIndex).getCameraSelector(), mImageAnalysis);
                } catch (Exception restoreEx) {
                    Log.e(TAG, "恢复原相机失败: " + restoreEx.getMessage());
                }
            }
            return new CameraSwitchResult(CameraSwitchResult.STATUS_FAILED, -1, null);
        }
    }

    @Override
    public void surfaceDestroyed(SurfaceHolder holder) {
        super.surfaceDestroyed(holder);
        synchronized (mSyncLock) {
            mSurfaceExist = false;
            checkCurrentState();
        }
        queueEvent(() -> {
            synchronized (mSyncLock) {
                if (mPassThroughRenderer != null) {
                    mPassThroughRenderer.destroy();
                }
                if (mPointCloudRenderer != null) {
                    mPointCloudRenderer.destroy();
                    mPointCloudRenderer = null;
                }
            }
        });
    }

    // GL 线程上传预览位图，尺寸变化(90/270 时长宽互换)时重建纹理，否则 texSubImage2D 会失败
    private void uploadPreviewTexture(Bitmap bitmap) {
        if (mImageTextureId != 0 && (bitmap.getWidth() != mImageTextureW || bitmap.getHeight() != mImageTextureH)) {
            GLES20.glDeleteTextures(1, new int[]{mImageTextureId}, 0);
            mImageTextureId = 0;
        }
        if (mImageTextureId == 0) {
            mImageTextureId = GLUtils.loadTexture(bitmap, 0);
        } else {
            GLUtils.loadTexture(bitmap, mImageTextureId);
        }
        if (mCameraPreviewEnabled && mMenthaAR != null) {
            mMenthaAR.setPreviewTimeNs(bitmapTimeNs);
            if (bitmapCorrection != null && uploadedCorrection != bitmapCorrection) {
                uploadedCorrection = bitmapCorrection;
                postDisplayCorrection(bitmapCorrection);
            }
        }
        mImageTextureW = bitmap.getWidth();
        mImageTextureH = bitmap.getHeight();
    }

    // 原 Java 转换路径（native 转换不可用时的回退）：整帧拷出 RGBA，再一次遍历同时写灰度 byte[] 与预览 int[]
    private void analyzeJavaPath(ByteBuffer buf, int rowStride, int w, int h,
                                 DisplayCorrection correction, boolean ipcReady, long captureTimeNs) {
        int requiredSize = w * h;
        int rgbaSize = w * h * 4;

        if (mRgbaBuffers == null) {
            mRgbaBuffers = new byte[2][];
        }
        if (mRgbaBuffers[mSendPing] == null || mRgbaBuffers[mSendPing].length < rgbaSize) {
            mRgbaBuffers[mSendPing] = new byte[rgbaSize];
        }
        byte[] rgbaBuf = mRgbaBuffers[mSendPing];

        int bufPos = buf.position();
        if (rowStride == w * 4) {
            buf.get(rgbaBuf, 0, Math.min(buf.remaining(), rgbaSize));
        } else {
            for (int row = 0; row < h; row++) {
                buf.position(bufPos + row * rowStride);
                buf.get(rgbaBuf, row * w * 4, Math.min(w * 4, buf.remaining()));
            }
        }
        buf.position(bufPos);

        if (mYuvSendBuffers == null) {
            mYuvSendBuffers = new byte[2][];
        }
        if (mYuvSendBuffers[mSendPing] == null || mYuvSendBuffers[mSendPing].length < requiredSize) {
            mYuvSendBuffers[mSendPing] = new byte[requiredSize];
        }
        byte[] yBuf = mYuvSendBuffers[mSendPing];

        final int displaySize = correction.displayWidth * correction.displayHeight;
        final int rowStep = correction.previewRowStep();

        synchronized (mSyncLock) {
            ensureCacheBitmap(correction.displayWidth, correction.displayHeight);
            boolean previewVisible = mCameraPreviewEnabled
                    && mCacheBitmap != null && !mCacheBitmap.isRecycled();
            if (previewVisible && (mCachePixels == null || mCachePixels.length < displaySize)) {
                mCachePixels = new int[displaySize];
            }
            int[] previewPixels = previewVisible ? mCachePixels : null;

            // 一次遍历同时写两路：灰度按原始像素序供 SLAM 使用，
            // ARGB 按矫正后的目标坐标写入，无需额外翻转
            for (int y = 0; y < h; y++) {
                final int srcRowOffset = y * w * 4;
                final int yRowOffset = y * w;
                int dstIdx = previewPixels != null ? correction.previewRowBase(y) : 0;
                for (int x = 0; x < w; x++) {
                    int srcIdx = srcRowOffset + x * 4;
                    int r = rgbaBuf[srcIdx] & 0xFF;
                    int g = rgbaBuf[srcIdx + 1] & 0xFF;
                    int b = rgbaBuf[srcIdx + 2] & 0xFF;
                    yBuf[yRowOffset + x] = (byte) ((r * 77 + g * 150 + b * 29) >> 8);
                    if (previewPixels != null) {
                        previewPixels[dstIdx] = 0xFF000000 | (r << 16) | (g << 8) | b;
                        dstIdx += rowStep;
                    }
                }
            }

            if (previewPixels != null) {
                bitmapTimeNs = captureTimeNs;
                bitmapCorrection = correction;
                mCacheBitmap.setPixels(previewPixels, 0, correction.displayWidth, 0, 0,
                        correction.displayWidth, correction.displayHeight);
                queueEvent(() -> {
                    synchronized (mSyncLock) {
                        if (mSurfaceExist && mCacheBitmap != null && !mCacheBitmap.isRecycled()) {
                            uploadPreviewTexture(mCacheBitmap);
                        }
                    }
                });
                requestRender();
            }
        }

        if (ipcReady) {
            if (mIsIpcProcessing.compareAndSet(false, true)) {
                final byte[] sendBuffer = yBuf;
                mSendPing ^= 1;
                final int frameW = w;
                final int frameH = h;
                if (mIpcSendExecutor != null && !mIpcSendExecutor.isShutdown()) {
                    mIpcSendExecutor.execute(() -> {
                        try {
                            mMenthaAR.submitFrame(sendBuffer, frameW, frameH, captureTimeNs);
                            if (mPendingDetectPlane) {
                                mPendingDetectPlane = false;
                                mMenthaAR.detectPlane();
                            }
                        } catch (Exception e) {
                            Log.e(TAG, "异步 IPC 发送帧异常: " + e.getMessage());
                        } finally {
                            mIsIpcProcessing.set(false);
                        }
                    });
                } else {
                    mIsIpcProcessing.set(false);
                }
            }
        }
    }

    private class CameraRenderer implements GLSurfaceView.Renderer {
        @Override
        public void onSurfaceCreated(GL10 gl, EGLConfig config) {
            Bitmap bitmap = Bitmap.createBitmap(CameraResolution.width, CameraResolution.height, Bitmap.Config.ARGB_8888);
            bitmap.eraseColor(0xFF000000);
            mImageTextureId = GLUtils.loadTexture(bitmap, 0);
            if (mCameraPreviewEnabled && mMenthaAR != null) {
            mMenthaAR.setPreviewTimeNs(bitmapTimeNs);
            if (bitmapCorrection != null && uploadedCorrection != bitmapCorrection) {
                uploadedCorrection = bitmapCorrection;
                postDisplayCorrection(bitmapCorrection);
            }
        }
        mImageTextureW = bitmap.getWidth();
            mImageTextureH = bitmap.getHeight();
            bitmap.recycle();

            mPassThroughRenderer.init();

            mPointCloudRenderer = new GLPointCloudRenderer();
            mPointCloudRenderer.init();
            mPointCloudSeq = -1; // 新的渲染器没有数据，下一次绘制强制重新读取点云
        }

        @Override
        public void onSurfaceChanged(GL10 gl, int width, int height) {
            mPassThroughRenderer.onSurfaceChanged(width, height);
            synchronized (mSyncLock) {
                mSurfaceExist = true;
                checkCurrentState();
            }
        }

        @Override
        public void onDrawFrame(GL10 gl) {
            GLES20.glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
            GLES20.glClear(GLES20.GL_DEPTH_BUFFER_BIT | GLES20.GL_COLOR_BUFFER_BIT);

            // EGL 上下文保留而 GL 对象已销毁时 onSurfaceCreated 不会重入，需在此重建
            if (!mPassThroughRenderer.isReady()) {
                mPassThroughRenderer.init();
            }
            if (mPointCloudRenderer == null) {
                mPointCloudRenderer = new GLPointCloudRenderer();
                mPointCloudRenderer.init();
                mPointCloudSeq = -1;
            }

            // 相机画面关闭时不绘制预览层，仅保留上面的纯黑清屏（点云与 AR 物体仍可叠加显示）
            if (mCameraPreviewEnabled) {
                mPassThroughRenderer.onDrawFrame(mImageTextureId);
            }

            if (mMenthaAR != null && mMenthaAR.isConnected() && mPointCloudRenderer != null) {
                // 一次读取位姿 + 状态快照（复用对象，无分配）；只在 SDK 点云版本号变化时才重新读取并上传 VBO
                final boolean hasResult = mMenthaAR.readResult(mSlamResult);
                final MenthaAR.Result result = mSlamResult;
                final boolean pcChanged = hasResult && result.pointCloudId != mPointCloudSeq;
                if (hasResult && pcChanged) {
                    final int points = mMenthaAR.readPointCloud(mPointCloudBuffer);
                    mPointCloudPoints = points;
                    // 读到数据才推进版本号，读取被服务端重写打断时下一帧重试，不会丢一整帧点云。
                    if (points > 0) {
                        mPointCloudSeq = result.pointCloudId;
                    }
                }
                final int points = mPointCloudPoints;
                if (hasResult && points > 0) {
                    final int floats = points * MenthaAR.POINT_CLOUD_FLOATS_PER_POINT;
                    // 点云在相机坐标系 (RDF)，右乘对角阵 diag(1,-1,-1,1) 数学上恒等于将第1列与第2列取反
                    System.arraycopy(result.projection, 0, mVPMatrix, 0, 16);
                    mVPMatrix[4] = -mVPMatrix[4];
                    mVPMatrix[5] = -mVPMatrix[5];
                    mVPMatrix[6] = -mVPMatrix[6];
                    mVPMatrix[7] = -mVPMatrix[7];
                    mVPMatrix[8] = -mVPMatrix[8];
                    mVPMatrix[9] = -mVPMatrix[9];
                    mVPMatrix[10] = -mVPMatrix[10];
                    mVPMatrix[11] = -mVPMatrix[11];

                    // 显示层矫正(方向/镜像)左乘到投影矩阵：与预览位图的矫正严格等价，
                    // 因此点云始终与屏上所见画面逐像素对齐，而与 SLAM 内部坐标系无关
                    final DisplayCorrection correction = mDisplayCorrection;
                    float[] drawMatrix = mVPMatrix;
                    if (correction != null && correction.needsCorrection()) {
                        Matrix.multiplyMM(mDisplayVPMatrix, 0, correction.getNdcTransform(), 0, mVPMatrix, 0);
                        drawMatrix = mDisplayVPMatrix;
                    }

                    if (pcChanged) mPointCloudRenderer.updatePoints(mPointCloudBuffer, floats);
                    GLES20.glDisable(GLES20.GL_DEPTH_TEST);
                    mPointCloudRenderer.draw(drawMatrix);
                    GLES20.glEnable(GLES20.GL_DEPTH_TEST);
                }
            }
        }
    }
}