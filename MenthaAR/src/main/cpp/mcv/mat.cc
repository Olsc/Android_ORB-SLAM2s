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

// 本文件须以 -ffp-contract=off 编译：矩阵运算的逐元素结果不依赖目标平台是否有乘加融合指令

#include "mcv/mat.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "mcv/linalg.h"

#ifdef MCV_BOUNDS_CHECK
#include <cstdio>
#include <dlfcn.h>
#include <unwind.h>
#endif

namespace mcv
{

#ifdef MCV_BOUNDS_CHECK
namespace
{

struct TraceState
{
    int n;
};

_Unwind_Reason_Code TraceCb(struct _Unwind_Context* ctx, void* arg)
{
    TraceState* st = (TraceState*)arg;
    const uintptr_t pc = _Unwind_GetIP(ctx);
    Dl_info info;
    if (pc && dladdr((void*)pc, &info) && info.dli_fname)
        std::fprintf(stderr, "  #%d pc %p (%s + 0x%zx)\n", st->n, (void*)pc, info.dli_fname, (size_t)(pc - (uintptr_t)info.dli_fbase));
    else
        std::fprintf(stderr, "  #%d pc %p\n", st->n, (void*)pc);
    return ++st->n >= 14 ? _URC_END_OF_STACK : _URC_NO_REASON;
}

}

namespace detail
{

void BoundsFail(const char* what, int a, int b, int c)
{
    std::fprintf(stderr, "MCV 边界检查失败: %s (%d, %d, %d)\n", what, a, b, c);
    TraceState st = {0};
    _Unwind_Backtrace(TraceCb, &st);
    std::fflush(stderr);
    std::abort();
}

}
#endif

namespace
{

[[noreturn]] void Fail(const char* msg)
{
    throw Exception(msg);
}

inline uint8_t* Align64(void* p)
{
    return (uint8_t*)(((uintptr_t)p + 63) & ~(uintptr_t)63);
}

template <typename T>
inline T Cast(double v);
template <> inline float Cast<float>(double v) { return (float)v; }
template <> inline double Cast<double>(double v) { return v; }

inline uint8_t SatU8(double v)
{
    long r = std::lrint(v);
    return (uint8_t)(r < 0 ? 0 : (r > 255 ? 255 : r));
}

}

Mat::Mat(const Mat& m, const Range& rr, const Range& cr)
    : flags(m.flags), rows(0), cols(0), data(nullptr), step(m.step), u(m.u)
{
    const bool allRows = rr.start == INT32_MIN && rr.end == INT32_MAX;
    const bool allCols = cr.start == INT32_MIN && cr.end == INT32_MAX;
    const int r0 = allRows ? 0 : rr.start, r1 = allRows ? m.rows : rr.end;
    const int c0 = allCols ? 0 : cr.start, c1 = allCols ? m.cols : cr.end;
    if (r0 < 0 || r1 > m.rows || r0 > r1 || c0 < 0 || c1 > m.cols || c0 > c1)
        Fail("Mat: 子矩阵范围越界");
    rows = r1 - r0;
    cols = c1 - c0;
    data = m.data ? m.data + step * (size_t)r0 + (size_t)c0 * elemSize() : nullptr;
    if (rows == 0 || cols == 0)
    {
        rows = cols = 0;
        data = nullptr;
        u = nullptr;
        return;
    }
    addref();
}

Mat::Mat(const Mat& m, const Rect& roi)
    : flags(m.flags), rows(roi.height), cols(roi.width), data(nullptr), step(m.step), u(m.u)
{
    if (roi.x < 0 || roi.y < 0 || roi.width < 0 || roi.height < 0 || roi.x + roi.width > m.cols || roi.y + roi.height > m.rows)
        Fail("Mat: 子矩阵范围越界");
    if (rows == 0 || cols == 0)
    {
        rows = cols = 0;
        u = nullptr;
        return;
    }
    data = m.data + step * (size_t)roi.y + (size_t)roi.x * elemSize();
    addref();
}

void Mat::create(int _rows, int _cols, int type)
{
    if (rows == _rows && cols == _cols && flags == type && data)
        return;
    release();
    if (_rows <= 0 || _cols <= 0)
    {
        flags = type;
        return;
    }
    const size_t esz = elemSizeOf(type);
    const size_t bytes = (size_t)_rows * (size_t)_cols * esz;
#ifdef MCV_BOUNDS_CHECK
    // 调试构建：数据区之后追加 64 字节金丝雀，释放时检查是否被越界写入
    void* raw = std::malloc(sizeof(detail::Buf) + 64 + bytes + 64);
    if (raw)
        std::memset((uint8_t*)raw + sizeof(detail::Buf) + 64 + bytes, 0xA5, 64);
#else
    void* raw = std::malloc(sizeof(detail::Buf) + 64 + bytes);
#endif
    if (!raw)
        Fail("Mat: 内存分配失败");
    detail::Buf* b = (detail::Buf*)raw;
    b->refs.store(1, std::memory_order_relaxed);
    b->raw = raw;
#ifdef MCV_BOUNDS_CHECK
    b->bytes = bytes;
    b->rows = _rows;
    b->cols = _cols;
    b->type = type;
#endif
    u = b;
    data = Align64((uint8_t*)raw + sizeof(detail::Buf));
    flags = type;
    rows = _rows;
    cols = _cols;
    step = (size_t)_cols * esz;
}

#ifdef MCV_BOUNDS_CHECK
void Mat::checkCanary() const
{
    const uint8_t* tail = (const uint8_t*)u->raw + sizeof(detail::Buf) + 64 + u->bytes;
    for (int i = 0; i < 64; ++i)
        if (tail[i] != 0xA5)
            detail::BoundsFail("Mat 缓冲尾部被越界写入", u->rows, u->cols, u->type);
}
#endif

void Mat::resize(size_t sz)
{
    if (cols != 1 && !empty())
        Fail("Mat::resize: 仅支持列向量");
    Mat m((int)sz, 1, empty() ? MCV_32F : flags, Scalar(0));
    const int keep = std::min((int)sz, rows);
    for (int i = 0; i < keep; ++i)
        std::memcpy(m.data + m.step * (size_t)i, data + step * (size_t)i, elemSize());
    *this = m;
}

Mat Mat::clone() const
{
    Mat m;
    copyTo(m);
    return m;
}

static bool Overlaps(const Mat& a, const Mat& b)
{
    if (a.empty() || b.empty()) return false;
    const auto aStart = reinterpret_cast<std::uintptr_t>(a.data);
    const auto bStart = reinterpret_cast<std::uintptr_t>(b.data);
    const auto aEnd = aStart + a.step * (size_t)(a.rows - 1) + (size_t)a.cols * a.elemSize();
    const auto bEnd = bStart + b.step * (size_t)(b.rows - 1) + (size_t)b.cols * b.elemSize();
    return aStart < bEnd && bStart < aEnd;
}

static void CopyRows(const Mat& src, const Mat& dst)
{
    if (src.data == dst.data && src.step == dst.step) return;
    const size_t rowBytes = (size_t)src.cols * src.elemSize();
    if (src.isContinuous() && dst.isContinuous())
    {
        std::memmove(dst.data, src.data, (size_t)src.rows * rowBytes);
        return;
    }

    const bool overlaps = Overlaps(src, dst);
    if (overlaps && src.step != dst.step)
    {
        // 不同步长的重叠视图需要独立的源快照。
        CopyRows(src.clone(), dst);
        return;
    }
    const bool backwards = overlaps && reinterpret_cast<std::uintptr_t>(dst.data) >
            reinterpret_cast<std::uintptr_t>(src.data);
    for (int i = 0; i < src.rows; ++i)
    {
        const int row = backwards ? src.rows - 1 - i : i;
        std::memmove(dst.data + dst.step * (size_t)row, src.ptr(row), rowBytes);
    }
}

void Mat::copyTo(Mat& dst) const
{
    if (empty())
    {
        dst.release();
        return;
    }
    if (!dst.empty() && (dst.rows != rows || dst.cols != cols || dst.flags != flags))
    {
        // 先复制，再释放可能持有源缓冲的目标。
        Mat replacement(rows, cols, flags);
        CopyRows(*this, replacement);
        dst = std::move(replacement);
        return;
    }
    dst.create(rows, cols, flags);
    CopyRows(*this, dst);
}

void Mat::copyTo(const Mat& dst) const
{
    if (empty() || dst.empty() || rows != dst.rows || cols != dst.cols || channels() != dst.channels())
        Fail("Mat::copyTo: 目标视图的尺寸与源不一致");
    if (flags == dst.flags)
    {
        CopyRows(*this, dst);
        return;
    }
    Mat tmp;
    convertTo(tmp, dst.flags);
    CopyRows(tmp, dst);
}

Mat& Mat::setTo(const Scalar& s)
{
    const int cn = channels();
    for (int i = 0; i < rows; ++i)
    {
        uint8_t* row = data + step * (size_t)i;
        for (int j = 0; j < cols; ++j)
            for (int c = 0; c < cn; ++c)
            {
                const double v = s[c < 4 ? c : 3];
                const size_t k = (size_t)j * cn + c;
                switch (depth())
                {
                case MCV_8U: ((uint8_t*)row)[k] = SatU8(v); break;
                case MCV_32S: ((int32_t*)row)[k] = (int32_t)std::lrint(v); break;
                case MCV_32F: ((float*)row)[k] = (float)v; break;
                case MCV_64F: ((double*)row)[k] = v; break;
                default: Fail("Mat::setTo: 不支持的元素类型");
                }
            }
    }
    return *this;
}

namespace
{

template <typename S, typename D>
void CvtLoop(const Mat& src, Mat& dst, double alpha, double beta, bool scaled, bool wide)
{
    for (int i = 0; i < src.rows; ++i)
    {
        const S* s = src.ptr<S>(i);
        D* d = dst.ptr<D>(i);
        const int n = src.cols * src.channels();
        if (!scaled)
        {
            for (int j = 0; j < n; ++j)
                d[j] = (D)s[j];
        }
        else if (wide)
        {
            for (int j = 0; j < n; ++j)
                d[j] = (D)((double)s[j] * alpha + beta);
        }
        else
        {
            const float a = (float)alpha, b = (float)beta;
            for (int j = 0; j < n; ++j)
                d[j] = (D)((float)s[j] * a + b);
        }
    }
}

template <typename S>
void CvtToU8(const Mat& src, Mat& dst, double alpha, double beta, bool scaled)
{
    for (int i = 0; i < src.rows; ++i)
    {
        const S* s = src.ptr<S>(i);
        uint8_t* d = dst.ptr<uint8_t>(i);
        const int n = src.cols * src.channels();
        if (!scaled)
            for (int j = 0; j < n; ++j)
                d[j] = SatU8((double)s[j]);
        else
        {
            const float a = (float)alpha, b = (float)beta;
            for (int j = 0; j < n; ++j)
                d[j] = SatU8((float)s[j] * a + b);
        }
    }
}

}

void Mat::convertTo(Mat& dst, int rtype, double alpha, double beta) const
{
    if (empty())
    {
        dst.release();
        return;
    }
    const int ddepth = rtype < 0 ? depth() : (rtype & 7);
    const int dtype = MCV_MAKETYPE(ddepth, channels());
    const bool scaled = alpha != 1 || beta != 0;
    if (ddepth == depth() && !scaled)
    {
        copyTo(dst);
        return;
    }
    Mat tmp;
    Mat* out = &dst;
    const bool reuse = dst.rows == rows && dst.cols == cols && dst.flags == dtype;
    // 重叠或需要重新分配时，先保留源缓冲并完成转换。
    if (!dst.empty() && (!reuse || Overlaps(*this, dst)))
        out = &tmp;
    out->create(rows, cols, dtype);
    const int sd = depth();
    const bool wide = sd == MCV_64F || ddepth == MCV_64F;
    if (ddepth == MCV_8U)
    {
        if (sd == MCV_8U) CvtToU8<uint8_t>(*this, *out, alpha, beta, scaled);
        else if (sd == MCV_32S) CvtToU8<int32_t>(*this, *out, alpha, beta, scaled);
        else if (sd == MCV_32F) CvtToU8<float>(*this, *out, alpha, beta, scaled);
        else if (sd == MCV_64F) CvtToU8<double>(*this, *out, alpha, beta, scaled);
        else Fail("Mat::convertTo: 不支持的元素类型");
    }
    else if (ddepth == MCV_32F)
    {
        if (sd == MCV_8U) CvtLoop<uint8_t, float>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_32S) CvtLoop<int32_t, float>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_32F) CvtLoop<float, float>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_64F) CvtLoop<double, float>(*this, *out, alpha, beta, scaled, wide);
        else Fail("Mat::convertTo: 不支持的元素类型");
    }
    else if (ddepth == MCV_64F)
    {
        if (sd == MCV_8U) CvtLoop<uint8_t, double>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_32S) CvtLoop<int32_t, double>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_32F) CvtLoop<float, double>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_64F) CvtLoop<double, double>(*this, *out, alpha, beta, scaled, wide);
        else Fail("Mat::convertTo: 不支持的元素类型");
    }
    else if (ddepth == MCV_32S)
    {
        if (sd == MCV_32F) CvtLoop<float, int32_t>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_64F) CvtLoop<double, int32_t>(*this, *out, alpha, beta, scaled, wide);
        else if (sd == MCV_8U) CvtLoop<uint8_t, int32_t>(*this, *out, alpha, beta, scaled, wide);
        else Fail("Mat::convertTo: 不支持的元素类型");
    }
    else
        Fail("Mat::convertTo: 不支持的目标元素类型");
    if (out == &tmp)
    {
        if (reuse)
            CopyRows(tmp, dst);
        else
            dst = std::move(tmp);
    }
}

Mat Mat::diag(int d) const
{
    if (d != 0)
        Fail("Mat::diag: 仅支持主对角线");
    const int n = std::min(rows, cols);
    Mat m;
    m.flags = flags;
    m.rows = n;
    m.cols = 1;
    m.data = data;
    m.step = step + elemSize();
    m.u = u;
    m.addref();
    return m;
}

Mat Mat::diag(const Mat& v)
{
    const int n = v.rows == 1 ? v.cols : v.rows;
    if (!(v.rows == 1 || v.cols == 1))
        Fail("Mat::diag: 需要向量");
    Mat m(n, n, v.flags, Scalar(0));
    const size_t esz = v.elemSize();
    for (int i = 0; i < n; ++i)
    {
        const uint8_t* src = v.rows == 1 ? v.data + (size_t)i * esz : v.data + v.step * (size_t)i;
        std::memcpy(m.data + m.step * (size_t)i + (size_t)i * esz, src, esz);
    }
    return m;
}

Mat Mat::reshape(int cn, int newRows) const
{
    if (cn != 0 && cn != channels())
        Fail("Mat::reshape: 暂不支持改变通道数");
    if (newRows == 0)
        newRows = rows;
    if (!isContinuous())
        Fail("Mat::reshape: 需要连续存储");
    const size_t totalElems = total();
    if (newRows <= 0 || totalElems % (size_t)newRows != 0)
        Fail("Mat::reshape: 尺寸不整除");
    Mat m(*this);
    m.rows = newRows;
    m.cols = (int)(totalElems / (size_t)newRows);
    m.step = (size_t)m.cols * elemSize();
    return m;
}

Mat Mat::t() const
{
    Mat dst;
    transpose(*this, dst);
    return dst;
}

Mat Mat::inv(int method) const
{
    Mat dst;
    invert(*this, dst, method);
    return dst;
}

double Mat::dot(const Mat& m) const
{
    if (flags != m.flags || total() != m.total())
        Fail("Mat::dot: 类型或尺寸不一致");
    double s = 0;
    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j)
        {
            if (depth() == MCV_32F) s += (double)at<float>(i, j) * m.at<float>(i, j);
            else if (depth() == MCV_64F) s += at<double>(i, j) * m.at<double>(i, j);
            else Fail("Mat::dot: 不支持的元素类型");
        }
    return s;
}

Mat Mat::cross(const Mat& m) const
{
    if (flags != m.flags || total() != 3)
        Fail("Mat::cross: 需要等类型的三维向量");
    Mat r(rows, cols, flags);
    if (depth() == MCV_32F)
    {
        const double a0 = at<float>(0), a1 = at<float>(1), a2 = at<float>(2);
        const double b0 = m.at<float>(0), b1 = m.at<float>(1), b2 = m.at<float>(2);
        r.at<float>(0) = (float)(a1 * b2 - a2 * b1);
        r.at<float>(1) = (float)(a2 * b0 - a0 * b2);
        r.at<float>(2) = (float)(a0 * b1 - a1 * b0);
    }
    else if (depth() == MCV_64F)
    {
        const double a0 = at<double>(0), a1 = at<double>(1), a2 = at<double>(2);
        const double b0 = m.at<double>(0), b1 = m.at<double>(1), b2 = m.at<double>(2);
        r.at<double>(0) = a1 * b2 - a2 * b1;
        r.at<double>(1) = a2 * b0 - a0 * b2;
        r.at<double>(2) = a0 * b1 - a1 * b0;
    }
    else
        Fail("Mat::cross: 不支持的元素类型");
    return r;
}

Mat Mat::eye(int r, int c, int type)
{
    Mat m(r, c, type, Scalar(0));
    const int n = std::min(r, c);
    for (int i = 0; i < n; ++i)
    {
        if ((type & 7) == MCV_32F) m.at<float>(i, i) = 1.f;
        else if ((type & 7) == MCV_64F) m.at<double>(i, i) = 1.0;
        else if ((type & 7) == MCV_8U) m.at<uint8_t>(i, i) = 1;
        else if ((type & 7) == MCV_32S) m.at<int32_t>(i, i) = 1;
    }
    return m;
}

namespace
{

void CheckFloat(const Mat& a, const char* what)
{
    if (a.empty() || (a.depth() != MCV_32F && a.depth() != MCV_64F) || a.channels() != 1)
        Fail(what);
}

template <typename T>
void Gemm(const Mat& a, const Mat& b, Mat& d)
{
    const int m = a.rows, n = a.cols, p = b.cols;
    for (int i = 0; i < m; ++i)
    {
        const T* ai = a.ptr<T>(i);
        T* di = d.ptr<T>(i);
        for (int j = 0; j < p; ++j)
        {
            double s = 0;
            for (int k = 0; k < n; ++k)
                s += (double)ai[k] * (double)b.at<T>(k, j);
            di[j] = (T)s;
        }
    }
}

template <typename T, typename Op>
void Elementwise(const Mat& a, const Mat& b, Mat& d, Op op)
{
    for (int i = 0; i < a.rows; ++i)
    {
        const T* pa = a.ptr<T>(i);
        const T* pb = b.ptr<T>(i);
        T* pd = d.ptr<T>(i);
        for (int j = 0; j < a.cols; ++j)
            pd[j] = op(pa[j], pb[j]);
    }
}

Mat Scale(const Mat& a, double s)
{
    CheckFloat(a, "Mat: 数乘需要 float/double 矩阵");
    Mat d(a.rows, a.cols, a.flags);
    for (int i = 0; i < a.rows; ++i)
    {
        if (a.depth() == MCV_32F)
        {
            const float f = (float)s;
            const float* pa = a.ptr<float>(i);
            float* pd = d.ptr<float>(i);
            for (int j = 0; j < a.cols; ++j)
                pd[j] = pa[j] * f;
        }
        else
        {
            const double* pa = a.ptr<double>(i);
            double* pd = d.ptr<double>(i);
            for (int j = 0; j < a.cols; ++j)
                pd[j] = pa[j] * s;
        }
    }
    return d;
}

}

Mat operator*(const Mat& a, const Mat& b)
{
    CheckFloat(a, "Mat: 乘法需要 float/double 矩阵");
    if (a.flags != b.flags || a.cols != b.rows)
        Fail("Mat: 矩阵乘法的类型或尺寸不匹配");
    Mat d(a.rows, b.cols, a.flags);
    if (a.depth() == MCV_32F)
        Gemm<float>(a, b, d);
    else
        Gemm<double>(a, b, d);
    return d;
}

Mat operator*(const Mat& a, double s) { return Scale(a, s); }
Mat operator*(double s, const Mat& a) { return Scale(a, s); }
Mat operator/(const Mat& a, double s) { return Scale(a, 1. / s); }

Mat operator+(const Mat& a, const Mat& b)
{
    CheckFloat(a, "Mat: 加法需要 float/double 矩阵");
    if (a.flags != b.flags || a.rows != b.rows || a.cols != b.cols)
        Fail("Mat: 加法的类型或尺寸不匹配");
    Mat d(a.rows, a.cols, a.flags);
    if (a.depth() == MCV_32F)
        Elementwise<float>(a, b, d, [](float x, float y) { return x + y; });
    else
        Elementwise<double>(a, b, d, [](double x, double y) { return x + y; });
    return d;
}

Mat operator-(const Mat& a, const Mat& b)
{
    CheckFloat(a, "Mat: 减法需要 float/double 矩阵");
    if (a.flags != b.flags || a.rows != b.rows || a.cols != b.cols)
        Fail("Mat: 减法的类型或尺寸不匹配");
    Mat d(a.rows, a.cols, a.flags);
    if (a.depth() == MCV_32F)
        Elementwise<float>(a, b, d, [](float x, float y) { return x - y; });
    else
        Elementwise<double>(a, b, d, [](double x, double y) { return x - y; });
    return d;
}

Mat operator-(const Mat& a) { return Scale(a, -1.0); }

Mat& operator+=(Mat& a, const Mat& b)
{
    a = a + b;
    return a;
}

Mat& operator-=(Mat& a, const Mat& b)
{
    a = a - b;
    return a;
}

Mat& operator*=(Mat& a, double s)
{
    a = a * s;
    return a;
}

Mat& operator/=(Mat& a, double s)
{
    a = a / s;
    return a;
}

void transpose(const Mat& src, Mat& dst)
{
    if (src.empty())
    {
        dst.release();
        return;
    }
    const size_t esz = src.elemSize();
    const bool overlaps = Overlaps(src, dst);

    Mat tmp;
    Mat& out = overlaps ? tmp : dst;
    const int dstRows = src.cols;
    const int dstCols = src.rows;
    out.create(dstRows, dstCols, src.flags);
    for (int i = 0; i < src.rows; ++i)
        for (int j = 0; j < src.cols; ++j)
            std::memcpy(out.data + out.step * (size_t)j + (size_t)i * esz, src.data + src.step * (size_t)i + (size_t)j * esz, esz);
    if (dst.data == src.data)
        dst = std::move(tmp);
    else if (overlaps)
        tmp.copyTo(dst);
}

double norm(const Mat& a)
{
    CheckFloat(a, "norm: 需要 float/double 矩阵");
    double s = 0;
    for (int i = 0; i < a.rows; ++i)
        for (int j = 0; j < a.cols; ++j)
        {
            const double v = a.depth() == MCV_32F ? (double)a.at<float>(i, j) : a.at<double>(i, j);
            s += v * v;
        }
    return std::sqrt(s);
}

double determinant(const Mat& a)
{
    CheckFloat(a, "determinant: 需要 float/double 矩阵");
    if (a.rows != a.cols)
        Fail("determinant: 需要方阵");
    Mat c = a.isContinuous() ? a : a.clone();
    return a.depth() == MCV_32F ? linalg::Determinant<float>(c.ptr<float>(), a.rows) : linalg::Determinant<double>(c.ptr<double>(), a.rows);
}

double invert(const Mat& src, Mat& dst, int method)
{
    CheckFloat(src, "invert: 需要 float/double 矩阵");
    const int n = src.rows;
    Mat c = src.isContinuous() ? src : src.clone();
    if (method == DECOMP_SVD)
    {
        // 伪逆：x = V * inv(W) * U^T
        const int m = src.rows, nn = src.cols;
        dst.create(nn, m, src.flags);
        if (src.depth() == MCV_32F)
        {
            std::vector<float> w, u, vt;
            linalg::Svd<float>(c.ptr<float>(), m, nn, 0, w, u, vt);
            const int nm = std::min(m, nn);
            linalg::SvdBackSubst<float>(m, nn, w.data(), 1, u.data(), nm, false, vt.data(), nn, true, (const float*)0, 0, 0, dst.ptr<float>(), (int)(dst.step / 4),
                                        (float)(DBL_EPSILON * 2));
            return w.front() >= FLT_EPSILON ? w.back() / w.front() : 0;
        }
        std::vector<double> w, u, vt;
        linalg::Svd<double>(c.ptr<double>(), m, nn, 0, w, u, vt);
        const int nm = std::min(m, nn);
        linalg::SvdBackSubst<double>(m, nn, w.data(), 1, u.data(), nm, false, vt.data(), nn, true, (const double*)0, 0, 0, dst.ptr<double>(), (int)(dst.step / 8),
                                     DBL_EPSILON * 2);
        return w.front() >= DBL_EPSILON ? w.back() / w.front() : 0;
    }
    if (src.rows != src.cols)
        Fail("invert: LU 求逆需要方阵");
    const bool reuse = dst.rows == n && dst.cols == n && dst.flags == src.flags;
    Mat tmp;
    Mat& out = dst.empty() || (reuse && dst.isContinuous()) ? dst : tmp;
    out.create(n, n, src.flags);
    bool ok;
    if (src.depth() == MCV_32F)
        ok = linalg::InvertLU<float>(c.ptr<float>(), n, out.ptr<float>());
    else
        ok = linalg::InvertLU<double>(c.ptr<double>(), n, out.ptr<double>());
    if (&out == &tmp)
    {
        if (reuse)
            tmp.copyTo(dst);
        else
            dst = std::move(tmp);
    }
    return ok ? 1.0 : 0.0;
}

}