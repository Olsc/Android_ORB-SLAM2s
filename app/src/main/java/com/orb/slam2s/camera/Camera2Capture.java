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

import android.annotation.SuppressLint;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.params.MeteringRectangle;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.util.Log;
import android.util.Size;
import android.view.Surface;

import androidx.annotation.NonNull;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

final class Camera2Capture {
    private static final String TAG = "Camera2Capture";

    interface Listener {
        void onStarted(Size size);
        void onImage(Image image);
        void onError();
    }

    static List<CameraPreviewView.CameraInfo> listCameras(CameraManager manager)
            throws CameraAccessException {
        List<CameraPreviewView.CameraInfo> cameras = new ArrayList<>();
        for (String id : manager.getCameraIdList()) {
            try {
                CameraCharacteristics characteristics = manager.getCameraCharacteristics(id);
                StreamConfigurationMap map = characteristics.get(
                        CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                Size[] sizes = map == null ? null : map.getOutputSizes(ImageFormat.YUV_420_888);
                if (sizes != null && sizes.length > 0) {
                    cameras.add(new CameraPreviewView.CameraInfo(id, characteristics,
                            chooseSize(sizes)));
                }
            } catch (CameraAccessException | IllegalArgumentException e) {
                Log.w(TAG, "无法读取相机 " + id, e);
            }
        }
        return Collections.unmodifiableList(cameras);
    }

    private static Size chooseSize(Size[] sizes) {
        int targetWidth = Math.max(CameraResolution.width, CameraResolution.height);
        int targetHeight = Math.min(CameraResolution.width, CameraResolution.height);
        double targetRatio = (double) targetWidth / targetHeight;
        Size best = sizes[0];
        double bestScore = Double.MAX_VALUE;
        for (Size size : sizes) {
            int width = size.getWidth();
            int height = size.getHeight();
            double ratioError = Math.abs((double) width / height - targetRatio);
            double sizeError = Math.abs(Math.log((double) width / targetWidth))
                    + Math.abs(Math.log((double) height / targetHeight));
            double score = (width < height ? 10 : 0) + 2 * ratioError + sizeError;
            if (score < bestScore) {
                best = size;
                bestScore = score;
            }
        }
        return best;
    }

    private final CameraManager manager;
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final HandlerThread thread = new HandlerThread("Camera2");
    private final Handler handler;

    // 目标由主线程更新。设备、会话和 ImageReader 由同一个相机线程管理。
    private volatile Capture target;
    private Capture current;
    private boolean released;

    Camera2Capture(CameraManager manager) {
        this.manager = manager;
        thread.start();
        handler = new Handler(thread.getLooper());
    }

    void open(CameraPreviewView.CameraInfo camera, Listener listener) {
        target = new Capture(camera, listener);
        handler.post(this::updateCamera);
    }

    void stop() {
        target = null;
        handler.post(this::updateCamera);
    }

    void release() {
        target = null;
        handler.post(() -> {
            released = true;
            updateCamera();
        });
    }

    void focusCenter() {
        handler.post(() -> {
            if (current != null && current == target && current.session != null) {
                current.focusCenter();
            }
        });
    }

    @SuppressLint("MissingPermission") // SplashActivity checks camera permission before launch.
    private void updateCamera() {
        Capture next = target;
        if (current != null) {
            if (current != next) current.close();
            // 等到 onClosed 再打开另一个设备，兼容一次只允许打开一个相机的手机。
            return;
        }
        if (released) {
            thread.quitSafely();
        } else if (next != null && !next.failed) {
            current = next;
            try {
                manager.openCamera(next.camera.id, next, handler);
            } catch (CameraAccessException | RuntimeException e) {
                current = null; // 打开失败时不会收到设备关闭回调。
                next.fail("打开相机失败", e);
                updateCamera();
            }
        }
    }

    private final class Capture extends CameraDevice.StateCallback {
        final CameraPreviewView.CameraInfo camera;
        final Listener listener;
        final Runnable resetFocus = this::resetFocus;
        CameraDevice device;
        CameraCaptureSession session;
        ImageReader reader;
        CaptureRequest.Builder request;
        int previewAfMode;
        boolean failed;

        Capture(CameraPreviewView.CameraInfo camera, Listener listener) {
            this.camera = camera;
            this.listener = listener;
        }

        @Override
        @SuppressWarnings("deprecation") // API 21 session overload.
        public void onOpened(@NonNull CameraDevice opened) {
            device = opened;
            if (this != target) {
                close();
                return;
            }
            try {
                Size size = camera.size;
                reader = ImageReader.newInstance(size.getWidth(), size.getHeight(),
                        ImageFormat.YUV_420_888, 3);
                reader.setOnImageAvailableListener(source -> {
                    if (this != target || source != reader) return;
                    try (Image image = source.acquireLatestImage()) {
                        if (image != null) listener.onImage(image);
                    } catch (RuntimeException e) {
                        Log.e(TAG, "相机帧处理失败", e);
                    }
                }, handler);
                Surface output = reader.getSurface();
                request = device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                request.addTarget(output);
                if (hasAfMode(CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE)) {
                    previewAfMode = CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE;
                    request.set(CaptureRequest.CONTROL_AF_MODE, previewAfMode);
                } else {
                    Integer mode = request.get(CaptureRequest.CONTROL_AF_MODE);
                    previewAfMode = mode == null ? CaptureRequest.CONTROL_AF_MODE_OFF : mode;
                }
                device.createCaptureSession(Collections.singletonList(output),
                        new CameraCaptureSession.StateCallback() {
                            @Override
                            public void onConfigured(@NonNull CameraCaptureSession configured) {
                                if (Capture.this != target || reader == null) {
                                    configured.close();
                                    return;
                                }
                                session = configured;
                                try {
                                    session.setRepeatingRequest(request.build(), null, handler);
                                    mainHandler.post(() -> {
                                        if (Capture.this == target) listener.onStarted(size);
                                    });
                                } catch (CameraAccessException | RuntimeException e) {
                                    fail("启动相机采集失败", e);
                                }
                            }

                            @Override
                            public void onConfigureFailed(@NonNull CameraCaptureSession configured) {
                                configured.close();
                                if (Capture.this == target) fail("配置相机采集失败", null);
                            }
                        }, handler);
            } catch (CameraAccessException | RuntimeException e) {
                fail("创建相机会话失败", e);
            }
        }

        @Override
        public void onDisconnected(@NonNull CameraDevice disconnected) {
            device = disconnected;
            fail("相机已断开", null);
        }

        @Override
        public void onError(@NonNull CameraDevice errored, int error) {
            device = errored;
            fail("相机错误 " + error, null);
        }

        @Override
        public void onClosed(@NonNull CameraDevice closed) {
            if (current == this) {
                current = null;
                updateCamera();
            }
        }

        void fail(String message, Exception error) {
            Log.w(TAG, camera.id + ": " + message, error);
            failed = true;
            close();
            mainHandler.post(() -> {
                if (this == target) listener.onError();
            });
        }

        void close() {
            handler.removeCallbacks(resetFocus);
            if (session != null) {
                session.close();
                session = null;
            }
            if (device != null) device.close();
            if (reader != null) {
                reader.close();
                reader = null;
            }
        }

        boolean hasAfMode(int targetMode) {
            int[] modes = camera.characteristics.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
            if (modes != null) {
                for (int mode : modes) {
                    if (mode == targetMode) return true;
                }
            }
            return false;
        }

        void focusCenter() {
            boolean autofocus = hasAfMode(CaptureRequest.CONTROL_AF_MODE_AUTO);
            handler.removeCallbacks(resetFocus);
            try {
                Rect sensor = camera.characteristics.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
                if (autofocus) {
                    request.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_CANCEL);
                    session.capture(request.build(), null, handler);
                    request.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_AUTO);
                }
                if (sensor != null) {
                    Rect center = new Rect(sensor);
                    center.inset(sensor.width() * 42 / 100, sensor.height() * 42 / 100);
                    MeteringRectangle[] region = {
                            new MeteringRectangle(center, MeteringRectangle.METERING_WEIGHT_MAX)};
                    setMeteringRegion(CameraCharacteristics.CONTROL_MAX_REGIONS_AF,
                            CaptureRequest.CONTROL_AF_REGIONS, region);
                    setMeteringRegion(CameraCharacteristics.CONTROL_MAX_REGIONS_AE,
                            CaptureRequest.CONTROL_AE_REGIONS, region);
                    setMeteringRegion(CameraCharacteristics.CONTROL_MAX_REGIONS_AWB,
                            CaptureRequest.CONTROL_AWB_REGIONS, region);
                }
                if (autofocus) {
                    request.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_START);
                    session.capture(request.build(), null, handler);
                    request.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_IDLE);
                }
                session.setRepeatingRequest(request.build(), null, handler);
                handler.postDelayed(resetFocus, 3000);
            } catch (CameraAccessException | RuntimeException e) {
                Log.w(TAG, "居中对焦失败", e);
                resetFocus();
            }
        }

        void resetFocus() {
            try {
                if (hasAfMode(CaptureRequest.CONTROL_AF_MODE_AUTO)) {
                    request.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_CANCEL);
                    session.capture(request.build(), null, handler);
                    request.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_IDLE);
                    request.set(CaptureRequest.CONTROL_AF_MODE, previewAfMode);
                }
                setMeteringRegion(CameraCharacteristics.CONTROL_MAX_REGIONS_AF,
                        CaptureRequest.CONTROL_AF_REGIONS, null);
                setMeteringRegion(CameraCharacteristics.CONTROL_MAX_REGIONS_AE,
                        CaptureRequest.CONTROL_AE_REGIONS, null);
                setMeteringRegion(CameraCharacteristics.CONTROL_MAX_REGIONS_AWB,
                        CaptureRequest.CONTROL_AWB_REGIONS, null);
                session.setRepeatingRequest(request.build(), null, handler);
            } catch (CameraAccessException | RuntimeException e) {
                Log.w(TAG, "恢复预览对焦失败", e);
            }
        }

        void setMeteringRegion(CameraCharacteristics.Key<Integer> maxRegions,
                               CaptureRequest.Key<MeteringRectangle[]> key, MeteringRectangle[] region) {
            Integer count = camera.characteristics.get(maxRegions);
            if (count != null && count > 0) request.set(key, region);
        }
    }
}