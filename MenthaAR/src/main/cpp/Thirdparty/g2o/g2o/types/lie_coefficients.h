#pragma once
#include "se3_ops.h"
#include <cmath>

namespace g2o {
namespace lie {
inline Vector3d rotationLog(Quaterniond q) {
    // 取短弧表示；pi 附近由四元数向量部恢复旋转轴。
    if (q.w() < 0) q.coeffs() *= -1.;
    const double n = q.vec().norm();
    if (n == 0.) return Vector3d::Zero();
    return (2. * std::atan2(n, q.w()) / n) * q.vec();
}

inline Quaterniond rotationExp(const Vector3d& w, double angle) {
    const double f = angle == 0. ? .5 : std::sin(.5 * angle) / angle;
    return Quaterniond(std::cos(.5 * angle), f*w.x(), f*w.y(), f*w.z());
}

// 计算积分 exp(u*(sigma*I+[w]x)) du，利用 [w]x^3=-theta^2*[w]x 化简幂次。
inline Matrix3d translationJacobian(const Vector3d& w, double theta, double sigma) {
    const double t2 = theta*theta, d = t2 + sigma*sigma;
    double a, b, c;
    if (d < .25) {
        // 使用 Horner 展开计算到 k=15 的级数 sum(X^k/(k+1)!)。
        a = b = 0.;
        c = 1.;
        for (int k=16; k>=2; --k) {
            const double nextB = (a + sigma*b)/k;
            a = (c + sigma*a - t2*b)/k;
            c = 1. + sigma*c/k;
            b = nextB;
        }
    } else {
        const double sinc = theta == 0. ? 1. : std::sin(theta)/theta;
        const double sh = theta == 0. ? .5 : std::sin(.5*theta)/theta;
        const double cosc = 2.*sh*sh;
        const double e = std::exp(sigma), em1 = std::expm1(sigma);
        c = sigma == 0. ? 1. : em1/sigma;
        a = (e*(sigma*sinc + t2*cosc) - em1)/d;
        b = (c + e*(sigma*cosc - sinc))/d;
    }
    const Matrix3d X = skew(w);
    return c*Matrix3d::Identity() + a*X + b*(X*X);
}
}
}