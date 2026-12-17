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

#include <jni.h>
#include <android/bitmap.h>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace {

const uint8_t* readPlane(JNIEnv* env, jobject buffer, int stride, int step, int width, int height) {
    if (!buffer || step < 1 || stride < (jlong)(width - 1) * step + 1) return nullptr;
    jlong needed = (jlong)(height - 1) * stride + (jlong)(width - 1) * step + 1;
    if (env->GetDirectBufferCapacity(buffer) < needed) return nullptr;
    return static_cast<const uint8_t*>(env->GetDirectBufferAddress(buffer));
}

uint32_t channel(int value) {
    return std::max(0, std::min(255, (value + 128) >> 8));
}

}  // namespace

// Y 平面按原始像素顺序写入 SLAM 缓冲，颜色转换仅在预览开启时执行。
extern "C" JNIEXPORT jboolean JNICALL
Java_com_orb_slam2s_camera_FrameConverter_nativeConvert(
        JNIEnv* env, jclass,
        jobject yBuffer, jint yStride, jobject uBuffer, jobject vBuffer, jint uvStride, jint uvStep,
        jint width, jint height, jobject grayBuffer, jobject bitmap,
        jint ax, jint ay, jint cx, jint bx, jint by, jint cy) {
    if (width <= 0 || height <= 0) return JNI_FALSE;
    const uint8_t* y = readPlane(env, yBuffer, yStride, 1, width, height);
    if (!y) return JNI_FALSE;

    uint8_t* gray = nullptr;
    if (grayBuffer) {
        gray = static_cast<uint8_t*>(env->GetDirectBufferAddress(grayBuffer));
        if (!gray || env->GetDirectBufferCapacity(grayBuffer) < (jlong)width * height) return JNI_FALSE;
    }

    const uint8_t* u = nullptr;
    const uint8_t* v = nullptr;
    void* bitmapPixels = nullptr;
    AndroidBitmapInfo info{};
    if (bitmap) {
        const int chromaWidth = (width + 1) / 2;
        const int chromaHeight = (height + 1) / 2;
        u = readPlane(env, uBuffer, uvStride, uvStep, chromaWidth, chromaHeight);
        v = readPlane(env, vBuffer, uvStride, uvStep, chromaWidth, chromaHeight);
        if (!u || !v) return JNI_FALSE;
        if (AndroidBitmap_getInfo(env, bitmap, &info) != ANDROID_BITMAP_RESULT_SUCCESS
                || info.format != ANDROID_BITMAP_FORMAT_RGBA_8888) return JNI_FALSE;
        // 仿射变换的极值在四个角上，锁位图前检查目标范围。
        for (int row : {0, height - 1}) {
            for (int col : {0, width - 1}) {
                int dstX = ax * col + ay * row + cx;
                int dstY = bx * col + by * row + cy;
                if (dstX < 0 || dstY < 0 || (uint32_t)dstX >= info.width
                        || (uint32_t)dstY >= info.height) return JNI_FALSE;
            }
        }
        if (AndroidBitmap_lockPixels(env, bitmap, &bitmapPixels) != ANDROID_BITMAP_RESULT_SUCCESS
                || !bitmapPixels) return JNI_FALSE;
    }

    const auto pixelStride = static_cast<ptrdiff_t>(info.stride / sizeof(uint32_t));
    const auto dstStep = bx * pixelStride + ax;
    auto* pixels = static_cast<uint32_t*>(bitmapPixels);
    for (int row = 0; row < height; ++row) {
        const uint8_t* luma = y + (size_t)row * yStride;
        if (gray) memcpy(gray + (size_t)row * width, luma, width);
        if (!bitmap) continue;
        const size_t uvBase = (size_t)(row / 2) * uvStride;
        auto dst = (by * row + cy) * pixelStride + ay * row + cx;
        for (int x = 0; x < width; ++x, dst += dstStep) {
            const size_t chromaIndex = uvBase + (size_t)(x / 2) * uvStep;
            const int luminance = 298 * std::max(0, (int)luma[x] - 16);
            const int cb = u[chromaIndex] - 128;
            const int cr = v[chromaIndex] - 128;
            const uint32_t red = channel(luminance + 409 * cr);
            const uint32_t green = channel(luminance - 100 * cb - 208 * cr);
            const uint32_t blue = channel(luminance + 516 * cb);
            pixels[dst] = 0xff000000u | (blue << 16) | (green << 8) | red;
        }
    }

    if (bitmap) AndroidBitmap_unlockPixels(env, bitmap);
    return JNI_TRUE;
}