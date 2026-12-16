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
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraManager;
import android.hardware.display.DisplayManager;
import android.media.Image;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.AttributeSet;
import android.util.Log;
import android.util.Size;
import android.view.Display;
import android.view.Surface;
import android.view.SurfaceHolder;
import android.view.View;

import com.orb.slam2s.ipc.MenthaAR;
import com.orb.slam2s.graphics.AspectGLSurfaceView;
import com.orb.slam2s.graphics.DisplayCorrection;
import com.orb.slam2s.graphics.GLPassThroughRenderer;
import com.orb.slam2s.graphics.GLPointCloudRenderer;
import com.orb.slam2s.graphics.GLUtils;

import java.util.Collections;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

// 相机预览与图像流摄取视图(基于 Camera2 采集、YUV 帧转换、IPC 帧推送与 OpenGL 视图呈现)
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

    private Bitmap mCacheBitmap;
    private long bitmapTimeNs;
    private DisplayCorrection bitmapCorrection;
    private DisplayCorrection uploadedCorrection;
    private int mImageTextureId;
    private volatile boolean mRendererSet = false; // setRenderer 后才能 requestRender
    private int mImageTextureW, mImageTextureH; // 当前纹理尺寸，与预览位图不一致时重建

    private Camera2Capture mCapture;
    private Camera2Capture.Listener mCaptureListener;
    private final FrameConverter mFrameConverter = new FrameConverter();
    private ExecutorService mIpcSendExecutor;
    private List<CameraInfo> mAvailableCameraInfos = Collections.emptyList();
    private int mCurrentCameraIndex = -1;
    private boolean mSwitchingCamera;

    // 画面镜像/相机画面开关，仅作用于显示端并持久化，下次启动自动恢复；
    // 送往 SLAM 的灰度帧始终是相机原始像素，因此这些开关不改变地图坐标系与 MenthaAR 输出。
    private volatile boolean mMirrorVertical;
    private volatile boolean mMirrorHorizontal;
    private volatile boolean mCameraPreviewEnabled;
    private static final String PREFS_DISPLAY = "camera_display_settings";
    private static final String PREF_MIRROR_VERTICAL = "mirror_vertical";
    private static final String PREF_MIRROR_HORIZONTAL = "mirror_horizontal";
    // 相机画面开关：关闭时仅停止预览绘制，Camera2 仍持续取帧供 SLAM 使用
    private static final String PREF_CAMERA_PREVIEW = "camera_preview_enabled";

    // 当前生效的显示层矫正(方向 + 镜像)，由相机帧的 rotationDegrees 自动推导
    private volatile DisplayCorrection mDisplayCorrection;
    private volatile DisplayCorrectionListener mDisplayCorrectionListener;

    // 屏幕当前朝向(Surface.ROTATION_*)，由显示监听实时刷新；分析线程每帧读取。
    // 相机原始帧与设备坐标系固定不变，屏幕转动只改变"原始帧到屏幕"的显示矫正，不触碰 SLAM 输入。
    private volatile int mDisplayRotation = Surface.ROTATION_0;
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

    public interface CameraSwitchListener {
        void onResult(int status, CameraInfo camera);
    }

    public static final int SWITCH_SUCCESS = 0;
    public static final int SWITCH_SINGLE_CAMERA = 1;
    public static final int SWITCH_FAILED = 2;

    public static final class CameraInfo {
        public final String id;
        public final int lensFacing;
        final CameraCharacteristics characteristics;
        final Size size;
        final int sensorOrientation;
        final boolean realtimeTimestamps;

        CameraInfo(String id, CameraCharacteristics characteristics, Size size) {
            this.id = id;
            this.characteristics = characteristics;
            this.size = size;
            Integer facing = characteristics.get(CameraCharacteristics.LENS_FACING);
            lensFacing = facing == null ? -1 : facing;
            Integer orientation = characteristics.get(CameraCharacteristics.SENSOR_ORIENTATION);
            sensorOrientation = orientation == null ? 0 : orientation;
            Integer source = characteristics.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
            realtimeTimestamps = source != null
                    && source == CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME;
        }

        boolean isFrontFacing() {
            return lensFacing == CameraCharacteristics.LENS_FACING_FRONT;
        }

        int rotationDegrees(int displayRotation) {
            int degrees = displayRotation * 90;
            return (sensorOrientation + (isFrontFacing() ? degrees : -degrees) + 360) % 360;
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

    private void connectCamera() {
        CameraManager manager = (CameraManager) mContext.getSystemService(Context.CAMERA_SERVICE);
        try {
            mAvailableCameraInfos = manager == null ? Collections.emptyList()
                    : Camera2Capture.listCameras(manager);
        } catch (CameraAccessException | SecurityException e) {
            Log.e(TAG, "获取设备相机失败", e);
            mAvailableCameraInfos = Collections.emptyList();
        }
        mCurrentCameraIndex = -1;
        if (mAvailableCameraInfos.isEmpty()) {
            if (mFrameListener != null) mFrameListener.onCameraUnavailable(0);
            return;
        }

        if (mCapture == null) mCapture = new Camera2Capture(manager);
        mIpcSendExecutor = Executors.newSingleThreadExecutor();
        mSwitchingCamera = true;
        openCamera(pickDefaultCameraIndex(), -1, null);
    }

    private void disconnectCamera() {
        mCaptureListener = null;
        if (mCapture != null) mCapture.stop();
        mCurrentCameraIndex = -1;
        mSwitchingCamera = false;
        if (mIpcSendExecutor != null) {
            mIpcSendExecutor.shutdown();
            mIpcSendExecutor = null;
        }
    }

    // 默认优先后摄，其次前摄，最后第一个可采集 YUV 的设备。
    private int pickDefaultCameraIndex() {
        int firstFront = -1;
        for (int i = 0; i < mAvailableCameraInfos.size(); i++) {
            CameraInfo info = mAvailableCameraInfos.get(i);
            if (info.lensFacing == CameraCharacteristics.LENS_FACING_BACK) return i;
            if (firstFront < 0 && info.isFrontFacing()) firstFront = i;
        }
        return firstFront < 0 ? 0 : firstFront;
    }

    private void openCamera(int index, int previousIndex, CameraSwitchListener completion) {
        CameraInfo info = mAvailableCameraInfos.get(index);
        mCaptureListener = new Camera2Capture.Listener() {
            private boolean sentMount;
            private boolean started;

            @Override
            public void onStarted(Size size) {
                started = true;
                mCurrentCameraIndex = index;
                mSwitchingCamera = false;
                if (mFrameListener != null) {
                    mFrameListener.onCameraStarted(size.getWidth(), size.getHeight());
                }
                if (completion != null) completion.onResult(SWITCH_SUCCESS, info);
            }

            @Override
            public void onImage(Image image) {
                synchronized (mSyncLock) {
                    if (mCaptureListener != this) return;
                    MenthaAR client = mMenthaAR;
                    if (!sentMount && client != null) {
                        client.setCameraMount(info.sensorOrientation, info.isFrontFacing());
                        sentMount = true;
                    }
                    analyzeImage(info, image, client);
                }
            }

            @Override
            public void onError() {
                boolean restorePrevious = !started && previousIndex >= 0;
                synchronized (mSyncLock) {
                    mCaptureListener = null;
                    mCurrentCameraIndex = -1;
                    mSwitchingCamera = restorePrevious;
                    if (restorePrevious) {
                        openCamera(previousIndex, -1, null);
                    } else if (mFrameListener != null) {
                        mFrameListener.onCameraUnavailable(mAvailableCameraInfos.size());
                    }
                }
                if (!started && completion != null) completion.onResult(SWITCH_FAILED, null);
            }
        };
        mCapture.open(info, mCaptureListener);
    }

    // 在相机线程处理；mSyncLock 保护位图和相机生命周期。
    private void analyzeImage(CameraInfo camera, Image image, MenthaAR client) {
        final int w = image.getWidth(), h = image.getHeight();
        final long timestamp = image.getTimestamp();
        final long captureTimeNs = camera.realtimeTimestamps && timestamp > 0
                ? timestamp : SystemClock.elapsedRealtimeNanos();
        final int rotation = camera.rotationDegrees(mDisplayRotation);
        DisplayCorrection correction = mDisplayCorrection;
        if (correction == null || correction.rawWidth != w || correction.rawHeight != h
                || correction.rotationDegrees != rotation || correction.mirrorH != mMirrorHorizontal
                || correction.mirrorV != mMirrorVertical) {
            correction = DisplayCorrection.create(w, h, rotation, mMirrorHorizontal, mMirrorVertical);
            mDisplayCorrection = correction;
            if (!mCameraPreviewEnabled) postDisplayCorrection(correction);
        }

        boolean ipcTaken = client != null && client.isConnected()
                && mIsIpcProcessing.compareAndSet(false, true);
        boolean submitted = false;
        try {
            final MenthaAR.Frame frame = ipcTaken ? client.beginFrame(w, h) : null;
            final boolean previewVisible = mCameraPreviewEnabled;
            if (previewVisible) ensureCacheBitmap(correction.displayWidth, correction.displayHeight);
            if (frame != null || previewVisible) {
                mFrameConverter.convert(image, frame != null ? frame.gray : null,
                        previewVisible ? mCacheBitmap : null, correction);
            }
            if (previewVisible) {
                bitmapTimeNs = captureTimeNs;
                bitmapCorrection = correction;
                queueEvent(() -> {
                    synchronized (mSyncLock) {
                        if (mSurfaceExist && mCacheBitmap != null && !mCacheBitmap.isRecycled()) {
                            uploadPreviewTexture(mCacheBitmap);
                        }
                    }
                });
                requestRender();
            }
            if (frame != null) {
                final Camera2Capture.Listener capture = mCaptureListener;
                mIpcSendExecutor.execute(() -> {
                    try {
                        // 与切换相机、下发安装参数使用同一把锁。
                        synchronized (mSyncLock) {
                            if (mCaptureListener != capture || !client.submitFrame(frame, captureTimeNs)) return;
                            if (mPendingDetectPlane) {
                                mPendingDetectPlane = false;
                                client.detectPlane();
                            }
                        }
                    } catch (Exception e) {
                        Log.e(TAG, "异步投递帧异常", e);
                    } finally {
                        mIsIpcProcessing.set(false);
                    }
                });
                submitted = true;
            }
            if (mFrameListener != null) mFrameListener.onCameraFrame();
        } finally {
            if (ipcTaken && !submitted) mIsIpcProcessing.set(false);
        }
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
        if (old == null || mCurrentCameraIndex < 0) return;
        final int degrees = mAvailableCameraInfos.get(mCurrentCameraIndex).rotationDegrees(rotation);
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
        disableView();
        if (mCapture != null) {
            mCapture.release();
            mCapture = null;
        }
        super.onDetachedFromWindow();
    }

    public void autoFocusCenter() {
        if (mCapture != null) mCapture.focusCenter();
    }

    public List<CameraInfo> getAvailableCameraInfos() {
        return mAvailableCameraInfos;
    }

    public int getCurrentCameraIndex() {
        return mCurrentCameraIndex;
    }

    public void switchCamera(CameraSwitchListener completion) {
        int count = mAvailableCameraInfos.size();
        if (count == 1) {
            completion.onResult(SWITCH_SINGLE_CAMERA, null);
        } else {
            switchCameraTo(count == 0 ? -1 : (mCurrentCameraIndex + 1) % count, completion);
        }
    }

    public void switchCameraTo(int index, CameraSwitchListener completion) {
        synchronized (mSyncLock) {
            if (mState != STATE_STARTED || mCapture == null || mSwitchingCamera
                    || index < 0 || index >= mAvailableCameraInfos.size()) {
                completion.onResult(SWITCH_FAILED, null);
                return;
            }
            mSwitchingCamera = true;
            openCamera(index, mCurrentCameraIndex, completion);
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
            }
            post(() -> {
                synchronized (mSyncLock) {
                    checkCurrentState();
                }
            });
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
