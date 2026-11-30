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

#ifndef MCV_TYPES_H
#define MCV_TYPES_H

#include <cassert>
#include <cmath>
#include <cstdint>
#include <exception>
#include <string>

// 与 OpenCV 同名的无符号整型别名，工程代码沿用这些写法
typedef unsigned char uchar;
typedef unsigned short ushort;

namespace mcv
{

// 轻量异常：数值/参数错误时抛出，what() 给出原因
class Exception : public std::exception
{
public:
    explicit Exception(const std::string& msg) : mMsg(msg) {}
    const char* what() const noexcept override { return mMsg.c_str(); }

private:
    std::string mMsg;
};

template <typename T>
struct Point_
{
    T x, y;
    Point_() : x(0), y(0) {}
    Point_(T _x, T _y) : x(_x), y(_y) {}
    template <typename U>
    explicit Point_(const Point_<U>& p) : x((T)p.x), y((T)p.y) {}
    T dot(const Point_& p) const { return x * p.x + y * p.y; }
    Point_& operator*=(T s) { x *= s; y *= s; return *this; }
    Point_& operator/=(T s) { x /= s; y /= s; return *this; }
    Point_& operator+=(const Point_& p) { x += p.x; y += p.y; return *this; }
    Point_& operator-=(const Point_& p) { x -= p.x; y -= p.y; return *this; }
};

template <typename T>
inline Point_<T> operator+(const Point_<T>& a, const Point_<T>& b) { return Point_<T>(a.x + b.x, a.y + b.y); }
template <typename T>
inline Point_<T> operator-(const Point_<T>& a, const Point_<T>& b) { return Point_<T>(a.x - b.x, a.y - b.y); }
template <typename T>
inline Point_<T> operator*(const Point_<T>& a, T s) { return Point_<T>(a.x * s, a.y * s); }
template <typename T>
inline bool operator==(const Point_<T>& a, const Point_<T>& b) { return a.x == b.x && a.y == b.y; }

template <typename T>
struct Point3_
{
    T x, y, z;
    Point3_() : x(0), y(0), z(0) {}
    Point3_(T _x, T _y, T _z) : x(_x), y(_y), z(_z) {}
    T dot(const Point3_& p) const { return x * p.x + y * p.y + z * p.z; }
    Point3_& operator*=(T s) { x *= s; y *= s; z *= s; return *this; }
    Point3_& operator/=(T s) { x /= s; y /= s; z /= s; return *this; }
    Point3_& operator+=(const Point3_& p) { x += p.x; y += p.y; z += p.z; return *this; }
    Point3_& operator-=(const Point3_& p) { x -= p.x; y -= p.y; z -= p.z; return *this; }
};

template <typename T>
inline Point3_<T> operator+(const Point3_<T>& a, const Point3_<T>& b) { return Point3_<T>(a.x + b.x, a.y + b.y, a.z + b.z); }
template <typename T>
inline Point3_<T> operator-(const Point3_<T>& a, const Point3_<T>& b) { return Point3_<T>(a.x - b.x, a.y - b.y, a.z - b.z); }
template <typename T>
inline Point3_<T> operator*(const Point3_<T>& a, T s) { return Point3_<T>(a.x * s, a.y * s, a.z * s); }

typedef Point_<int> Point;
typedef Point_<int> Point2i;
typedef Point_<float> Point2f;
typedef Point_<double> Point2d;
typedef Point3_<int> Point3i;
typedef Point3_<float> Point3f;
typedef Point3_<double> Point3d;

template <typename T>
struct Size_
{
    T width, height;
    Size_() : width(0), height(0) {}
    Size_(T w, T h) : width(w), height(h) {}
    T area() const { return width * height; }
    bool empty() const { return width <= 0 || height <= 0; }
};

template <typename T>
inline bool operator==(const Size_<T>& a, const Size_<T>& b) { return a.width == b.width && a.height == b.height; }
template <typename T>
inline bool operator!=(const Size_<T>& a, const Size_<T>& b) { return !(a == b); }

typedef Size_<int> Size;
typedef Size_<int> Size2i;
typedef Size_<float> Size2f;

template <typename T>
struct Rect_
{
    T x, y, width, height;
    Rect_() : x(0), y(0), width(0), height(0) {}
    Rect_(T _x, T _y, T w, T h) : x(_x), y(_y), width(w), height(h) {}
    T area() const { return width * height; }
    bool empty() const { return width <= 0 || height <= 0; }
};

typedef Rect_<int> Rect;

// 行/列区间 [start, end)
struct Range
{
    int start, end;
    Range() : start(0), end(0) {}
    Range(int s, int e) : start(s), end(e) {}
    int size() const { return end - start; }
    bool empty() const { return start == end; }
    static Range all() { return Range(INT32_MIN, INT32_MAX); }
};

template <typename T>
struct Scalar_
{
    T val[4];
    Scalar_() { val[0] = val[1] = val[2] = val[3] = 0; }
    Scalar_(T v0) { val[0] = v0; val[1] = val[2] = val[3] = 0; }
    Scalar_(T v0, T v1, T v2 = 0, T v3 = 0) { val[0] = v0; val[1] = v1; val[2] = v2; val[3] = v3; }
    static Scalar_ all(T v) { return Scalar_(v, v, v, v); }
    const T& operator[](int i) const { return val[i]; }
    T& operator[](int i) { return val[i]; }
};

typedef Scalar_<double> Scalar;

// 特征点：与 OpenCV 的 KeyPoint 同名同字段同默认值（size/angle/response/octave/class_id）
struct KeyPoint
{
    Point2f pt;
    float size;
    float angle;
    float response;
    int octave;
    int class_id;

    KeyPoint() : pt(0, 0), size(0), angle(-1), response(0), octave(0), class_id(-1) {}
    KeyPoint(Point2f _pt, float _size, float _angle = -1, float _response = 0, int _octave = 0, int _class_id = -1)
        : pt(_pt), size(_size), angle(_angle), response(_response), octave(_octave), class_id(_class_id) {}
    KeyPoint(float x, float y, float _size, float _angle = -1, float _response = 0, int _octave = 0, int _class_id = -1)
        : pt(x, y), size(_size), angle(_angle), response(_response), octave(_octave), class_id(_class_id) {}
};

// 取整：四舍五入到最近偶数（与 OpenCV 的 cvRound 一致）
inline int Round(int v) { return v; }
inline int Round(double v) { return (int)std::lrint(v); }
inline int Round(float v) { return (int)std::lrintf(v); }
inline int Floor(double v) { int i = (int)v; return i - (i > v); }
inline int Floor(float v) { int i = (int)v; return i - (i > v); }
inline int Ceil(double v) { int i = (int)v; return i + (i < v); }

}

#endif
