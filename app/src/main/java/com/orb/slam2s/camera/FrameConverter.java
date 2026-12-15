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

import android.graphics.Bitmap;
import android.media.Image;
import android.util.Log;

import com.orb.slam2s.graphics.DisplayCorrection;

import java.nio.ByteBuffer;

// Y 平面写入 SLAM 灰度帧，预览开启时同时将 YUV 转为带显示矫正的 ARGB。
final class FrameConverter {
    private static final String TAG = "FrameConverter";
    private static final boolean NATIVE_AVAILABLE;

    static {
        boolean loaded;
        try {
            System.loadLibrary("glb_renderer");
            loaded = true;
        } catch (UnsatisfiedLinkError e) {
            Log.w(TAG, "native 帧转换不可用，回退到 Java 路径", e);
            loaded = false;
        }
        NATIVE_AVAILABLE = loaded;
    }

    private int[] pixels;

    void convert(Image image, ByteBuffer gray, Bitmap bitmap, DisplayCorrection correction) {
        Image.Plane[] planes = image.getPlanes();
        // slice 同时应用每个平面的起始 position 和 limit（最后一行可能没有尾部填充）。
        ByteBuffer y = planes[0].getBuffer().slice();
        int yStride = planes[0].getRowStride();
        ByteBuffer u = bitmap == null ? null : planes[1].getBuffer().slice();
        ByteBuffer v = bitmap == null ? null : planes[2].getBuffer().slice();
        // YUV_420_888 的 Y 像素步长为 1，U/V 的行与像素步长相同。
        int uvStride = bitmap == null ? 0 : planes[1].getRowStride();
        int uvStep = bitmap == null ? 0 : planes[1].getPixelStride();
        if (NATIVE_AVAILABLE && nativeConvert(y, yStride, u, v, uvStride, uvStep,
                image.getWidth(), image.getHeight(), gray, bitmap,
                correction.ax(), correction.ay(), correction.cx(),
                correction.bx(), correction.by(), correction.cy())) {
            return;
        }
        convertJava(y, yStride, u, v, uvStride, uvStep, gray, bitmap, correction);
    }

    private void convertJava(ByteBuffer y, int yStride, ByteBuffer u, ByteBuffer v,
                             int uvStride, int uvStep, ByteBuffer gray, Bitmap bitmap,
                             DisplayCorrection correction) {
        int width = correction.rawWidth;
        int height = correction.rawHeight;
        if (bitmap != null && (pixels == null || pixels.length < width * height)) {
            pixels = new int[width * height];
        }
        int dstStep = correction.previewRowStep();
        for (int row = 0; row < height; row++) {
            int yBase = row * yStride;
            if (gray != null) {
                y.position(yBase);
                y.limit(yBase + width);
                gray.put(y);
                y.limit(y.capacity());
            }
            if (bitmap == null) continue;
            int uvBase = (row / 2) * uvStride;
            int dst = correction.previewRowBase(row);
            for (int x = 0; x < width; x++, dst += dstStep) {
                int chromaIndex = uvBase + (x / 2) * uvStep;
                int luma = 298 * Math.max(0, (y.get(yBase + x) & 0xff) - 16);
                int cb = (u.get(chromaIndex) & 0xff) - 128;
                int cr = (v.get(chromaIndex) & 0xff) - 128;
                int red = channel(luma + 409 * cr);
                int green = channel(luma - 100 * cb - 208 * cr);
                int blue = channel(luma + 516 * cb);
                pixels[dst] = 0xff000000 | (red << 16) | (green << 8) | blue;
            }
        }
        if (gray != null) gray.position(0);
        if (bitmap != null) {
            bitmap.setPixels(pixels, 0, correction.displayWidth, 0, 0,
                    correction.displayWidth, correction.displayHeight);
        }
    }

    // BT.601 limited-range YUV，和 native 路径使用相同的整数系数。
    private static int channel(int value) {
        return Math.max(0, Math.min(255, (value + 128) >> 8));
    }

    private static native boolean nativeConvert(ByteBuffer y, int yStride, ByteBuffer u,
                                                ByteBuffer v, int uvStride, int uvStep,
                                                int width, int height, ByteBuffer gray,
                                                Bitmap bitmap, int ax, int ay, int cx,
                                                int bx, int by, int cy);
}