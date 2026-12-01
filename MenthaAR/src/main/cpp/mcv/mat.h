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

#ifndef MCV_MAT_H
#define MCV_MAT_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "mcv/types.h"

// 元素类型编码：低 3 位为深度，其后为通道数-1（与 OpenCV 的编码一致）
#define MCV_8U 0
#define MCV_8S 1
#define MCV_16U 2
#define MCV_16S 3
#define MCV_32S 4
#define MCV_32F 5
#define MCV_64F 6
#define MCV_CN_SHIFT 3
#define MCV_MAKETYPE(depth, cn) ((depth) + (((cn) - 1) << MCV_CN_SHIFT))
#define MCV_8UC1 MCV_MAKETYPE(MCV_8U, 1)
#define MCV_8UC3 MCV_MAKETYPE(MCV_8U, 3)
#define MCV_8UC4 MCV_MAKETYPE(MCV_8U, 4)
#define MCV_32SC1 MCV_MAKETYPE(MCV_32S, 1)
#define MCV_32FC1 MCV_MAKETYPE(MCV_32F, 1)
#define MCV_64FC1 MCV_MAKETYPE(MCV_64F, 1)
#define MCV_PI 3.1415926535897932384626433832795

namespace mcv
{

namespace detail
{

#ifdef MCV_BOUNDS_CHECK
// 调试构建：矩阵元素访问越界时打印调用栈并终止
[[noreturn]] void BoundsFail(const char* what, int a, int b, int c);
#define MCV_CHECK_IDX(cond, what, a, b, c) ((cond) ? (void)0 : ::mcv::detail::BoundsFail(what, a, b, c))
#else
#define MCV_CHECK_IDX(cond, what, a, b, c) ((void)0)
#endif

// 共享缓冲头：引用计数与原始分配指针，头与数据在同一次分配内
struct Buf
{
    std::atomic<int> refs;
    void* raw;
#ifdef MCV_BOUNDS_CHECK
    size_t bytes;
    int rows, cols, type;
#endif
};

}

// 求逆方法
enum DecompType
{
    DECOMP_LU = 0,
    DECOMP_SVD = 1,
    DECOMP_EIG = 2
};

class Mat
{
public:
    int flags;       // 元素类型编码
    int rows, cols;
    uint8_t* data;
    size_t step;     // 每行字节数
    detail::Buf* u;  // 共享缓冲（外部数据为空）

    Mat() : flags(0), rows(0), cols(0), data(nullptr), step(0), u(nullptr) {}
    Mat(int _rows, int _cols, int type) : flags(0), rows(0), cols(0), data(nullptr), step(0), u(nullptr) { create(_rows, _cols, type); }
    Mat(Size size, int type) : flags(0), rows(0), cols(0), data(nullptr), step(0), u(nullptr) { create(size.height, size.width, type); }
    Mat(int _rows, int _cols, int type, const Scalar& s) : flags(0), rows(0), cols(0), data(nullptr), step(0), u(nullptr)
    {
        create(_rows, _cols, type);
        setTo(s);
    }
    // 引用外部数据，不拷贝、不管理其生命周期；step 为 0 表示行紧密排列
    Mat(int _rows, int _cols, int type, void* _data, size_t _step = 0)
        : flags(type), rows(_rows), cols(_cols), data((uint8_t*)_data), step(_step ? _step : (size_t)_cols * elemSizeOf(type)), u(nullptr) {}
    Mat(const Mat& m) : flags(m.flags), rows(m.rows), cols(m.cols), data(m.data), step(m.step), u(m.u) { addref(); }
    Mat(Mat&& m) noexcept : flags(m.flags), rows(m.rows), cols(m.cols), data(m.data), step(m.step), u(m.u) { m.reset(); }
    Mat(const Mat& m, const Range& rowRange, const Range& colRange = Range::all());
    Mat(const Mat& m, const Rect& roi);
    // 由点构造 2x1/3x1 列向量（拷贝数据）
    template <typename T>
    explicit Mat(const Point_<T>& p);
    template <typename T>
    explicit Mat(const Point3_<T>& p);
    ~Mat() { release(); }

    // 仅允许对左值赋值：对临时视图（如 M.col(3) 的结果）赋值只会重绑临时对象的头，不会写入 M，写入视图请用 copyTo
    Mat& operator=(const Mat& m) &
    {
        if (this != &m)
        {
            if (m.u)
                m.u->refs.fetch_add(1, std::memory_order_relaxed);
            release();
            flags = m.flags;
            rows = m.rows;
            cols = m.cols;
            data = m.data;
            step = m.step;
            u = m.u;
        }
        return *this;
    }
    Mat& operator=(Mat&& m) & noexcept
    {
        if (this != &m)
        {
            release();
            flags = m.flags;
            rows = m.rows;
            cols = m.cols;
            data = m.data;
            step = m.step;
            u = m.u;
            m.reset();
        }
        return *this;
    }

    static size_t elemSizeOf(int type)
    {
        static const unsigned char depthSize[8] = {1, 1, 2, 2, 4, 4, 8, 2};
        return (size_t)depthSize[type & 7] * (size_t)(((type >> MCV_CN_SHIFT) & 63) + 1);
    }

    int type() const { return flags; }
    int depth() const { return flags & 7; }
    int channels() const { return ((flags >> MCV_CN_SHIFT) & 63) + 1; }
    size_t elemSize() const { return elemSizeOf(flags); }
    size_t elemSize1() const { return elemSize() / (size_t)channels(); }
    size_t step1() const { return step / elemSize1(); }
    bool empty() const { return data == nullptr || rows == 0 || cols == 0; }
    size_t total() const { return (size_t)rows * (size_t)cols; }
    Size size() const { return Size(cols, rows); }
    bool isContinuous() const { return rows <= 1 || step == (size_t)cols * elemSize(); }

    // 分配；尺寸与类型已一致时保持原缓冲（含共享视图）不变
    void create(int _rows, int _cols, int type);
    void create(Size size, int type) { create(size.height, size.width, type); }
    // 行数扩缩到 sz，保留已有行，新增行补零
    void resize(size_t sz);
    void release()
    {
        if (u && u->refs.fetch_sub(1, std::memory_order_acq_rel) == 1)
        {
#ifdef MCV_BOUNDS_CHECK
            checkCanary();
#endif
            std::free(u->raw);
        }
        reset();
    }

    Mat clone() const;
    // 目标为空或尺寸/类型不同时重新分配；尺寸与类型已一致时直接写入（含对子矩阵视图的写入）
    void copyTo(Mat& dst) const;
    // 目标是已有尺寸的视图（如临时的 rowRange/colRange）：按目标的元素类型转换后写入，尺寸不一致时抛异常
    void copyTo(const Mat& dst) const;
    void convertTo(Mat& dst, int rtype, double alpha = 1, double beta = 0) const;
    Mat& setTo(const Scalar& s);

    Mat row(int i) const { return Mat(*this, Range(i, i + 1), Range::all()); }
    Mat col(int j) const { return Mat(*this, Range::all(), Range(j, j + 1)); }
    Mat rowRange(int a, int b) const { return Mat(*this, Range(a, b), Range::all()); }
    Mat rowRange(const Range& r) const { return Mat(*this, r, Range::all()); }
    Mat colRange(int a, int b) const { return Mat(*this, Range::all(), Range(a, b)); }
    Mat colRange(const Range& r) const { return Mat(*this, Range::all(), r); }
    Mat operator()(const Rect& roi) const { return Mat(*this, roi); }
    Mat operator()(const Range& r, const Range& c) const { return Mat(*this, r, c); }
    Mat diag(int d = 0) const;
    static Mat diag(const Mat& d);
    Mat reshape(int cn, int newRows = 0) const;

    Mat t() const;
    Mat inv(int method = DECOMP_LU) const;
    double dot(const Mat& m) const;
    Mat cross(const Mat& m) const;

    static Mat zeros(int rows, int cols, int type) { return Mat(rows, cols, type, Scalar(0)); }
    static Mat ones(int rows, int cols, int type) { return Mat(rows, cols, type, Scalar(1)); }
    static Mat eye(int rows, int cols, int type);

    template <typename T>
    T* ptr(int i = 0)
    {
        MCV_CHECK_IDX(i >= 0 && i < rows && data, "ptr 行越界", i, rows, cols);
        return (T*)(data + step * (size_t)i);
    }
    template <typename T>
    const T* ptr(int i = 0) const
    {
        MCV_CHECK_IDX(i >= 0 && i < rows && data, "ptr 行越界", i, rows, cols);
        return (const T*)(data + step * (size_t)i);
    }
    uint8_t* ptr(int i = 0)
    {
        MCV_CHECK_IDX(i >= 0 && i < rows && data, "ptr 行越界", i, rows, cols);
        return data + step * (size_t)i;
    }
    const uint8_t* ptr(int i = 0) const
    {
        MCV_CHECK_IDX(i >= 0 && i < rows && data, "ptr 行越界", i, rows, cols);
        return data + step * (size_t)i;
    }

    template <typename T>
    T& at(int i, int j)
    {
        MCV_CHECK_IDX(i >= 0 && i < rows && j >= 0 && (size_t)(j + 1) * sizeof(T) <= (size_t)cols * elemSize(), "at(i,j) 越界或类型尺寸不符", i, j, rows * 1000 + cols);
        return ((T*)(data + step * (size_t)i))[j];
    }
    template <typename T>
    const T& at(int i, int j) const
    {
        MCV_CHECK_IDX(i >= 0 && i < rows && j >= 0 && (size_t)(j + 1) * sizeof(T) <= (size_t)cols * elemSize(), "at(i,j) 越界", i, j, rows * 1000 + cols);
        return ((const T*)(data + step * (size_t)i))[j];
    }
    template <typename T>
    T& at(int i)
    {
        MCV_CHECK_IDX(i >= 0 && (size_t)i < total() * (size_t)channels() && data, "at(i) 越界", i, rows, cols);
        if (isContinuous())
            return ((T*)data)[i];
        if (cols == 1)
            return *(T*)(data + step * (size_t)i);
        return ((T*)(data + step * (size_t)(i / cols)))[i % cols];
    }
    template <typename T>
    const T& at(int i) const
    {
        MCV_CHECK_IDX(i >= 0 && (size_t)i < total() * (size_t)channels() && data, "at(i) 越界", i, rows, cols);
        if (isContinuous())
            return ((const T*)data)[i];
        if (cols == 1)
            return *(const T*)(data + step * (size_t)i);
        return ((const T*)(data + step * (size_t)(i / cols)))[i % cols];
    }

private:
#ifdef MCV_BOUNDS_CHECK
    void checkCanary() const;
#endif
    void reset()
    {
        flags = 0;
        rows = cols = 0;
        data = nullptr;
        step = 0;
        u = nullptr;
    }
    void addref()
    {
        if (u)
            u->refs.fetch_add(1, std::memory_order_relaxed);
    }
};

template <typename T>
struct DataDepth;
template <> struct DataDepth<uint8_t> { enum { value = MCV_8U }; };
template <> struct DataDepth<int8_t> { enum { value = MCV_8S }; };
template <> struct DataDepth<uint16_t> { enum { value = MCV_16U }; };
template <> struct DataDepth<int16_t> { enum { value = MCV_16S }; };
template <> struct DataDepth<int32_t> { enum { value = MCV_32S }; };
template <> struct DataDepth<float> { enum { value = MCV_32F }; };
template <> struct DataDepth<double> { enum { value = MCV_64F }; };

template <typename T>
Mat::Mat(const Point_<T>& p) : flags(0), rows(0), cols(0), data(nullptr), step(0), u(nullptr)
{
    create(2, 1, DataDepth<T>::value);
    ((T*)data)[0] = p.x;
    ((T*)(data + step))[0] = p.y;
}

template <typename T>
Mat::Mat(const Point3_<T>& p) : flags(0), rows(0), cols(0), data(nullptr), step(0), u(nullptr)
{
    create(3, 1, DataDepth<T>::value);
    ((T*)data)[0] = p.x;
    ((T*)(data + step))[0] = p.y;
    ((T*)(data + 2 * step))[0] = p.z;
}

template <typename T>
class MatCommaInit;

// 带元素类型的矩阵视图，支持 Mat_<float>(3, 1) << a, b, c 的逗号初始化
template <typename T>
class Mat_ : public Mat
{
public:
    Mat_() {}
    Mat_(int r, int c) : Mat(r, c, DataDepth<T>::value) {}
    Mat_(const Mat& m) : Mat(m) {}
    T& operator()(int i, int j) { return at<T>(i, j); }
    const T& operator()(int i, int j) const { return at<T>(i, j); }
    T& operator()(int i) { return at<T>(i); }
    const T& operator()(int i) const { return at<T>(i); }
};

template <typename T>
class MatCommaInit
{
public:
    MatCommaInit(const Mat_<T>& m, T first) : mMat(m), mIdx(0) { push(first); }
    template <typename V>
    MatCommaInit& operator,(V v)
    {
        push((T)v);
        return *this;
    }
    operator Mat() const { return mMat; }

private:
    void push(T v) { mMat.template at<T>(mIdx++) = v; }
    Mat_<T> mMat;
    int mIdx;
};

template <typename T, typename V>
inline MatCommaInit<T> operator<<(const Mat_<T>& m, V v)
{
    return MatCommaInit<T>(m, (T)v);
}

// 矩阵运算（同类型的 float/double 矩阵）。乘积按 double 累加后舍入；数乘与除法的系数先转为元素精度，
// 除以标量等价于乘以倒数（与 OpenCV 的表达式求值一致）
Mat operator*(const Mat& a, const Mat& b);
Mat operator*(const Mat& a, double s);
Mat operator*(double s, const Mat& a);
Mat operator/(const Mat& a, double s);
Mat operator+(const Mat& a, const Mat& b);
Mat operator-(const Mat& a, const Mat& b);
Mat operator-(const Mat& a);
Mat& operator+=(Mat& a, const Mat& b);
Mat& operator-=(Mat& a, const Mat& b);
Mat& operator*=(Mat& a, double s);
Mat& operator/=(Mat& a, double s);

void transpose(const Mat& src, Mat& dst);
double norm(const Mat& a);
double determinant(const Mat& a);
double invert(const Mat& src, Mat& dst, int method = DECOMP_LU);
inline void swap(Mat& a, Mat& b)
{
    Mat t(std::move(a));
    a = std::move(b);
    b = std::move(t);
}

}

#endif