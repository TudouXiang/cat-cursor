#pragma once

#include <QPointF>
#include <algorithm>
#include <array>
#include <cmath>

namespace Cat {
constexpr double pi = 3.14159265358979323846;
constexpr double tau = 2 * pi;
constexpr double deg = pi / 180;
inline const double viewSin = std::sin(22 * deg);
inline const double viewCos = std::cos(22 * deg);

inline double sq(double x)
{
    return x * x;
}

inline double clamp(double x, double a = 0, double b = 1)
{
    return std::clamp(x, a, b);
}

inline double fract(double x)
{
    return x - std::floor(x);
}

inline double smooth(double a, double b, double x)
{
    const double t = clamp((x - a) / (b - a));
    return t * t * (3 - 2 * t);
}

template <class T> T mix(T a, T b, double t)
{
    return a + (b - a) * t;
}

template <class T> T quad(T a, T b, T c, double t)
{
    return a * sq(1 - t) + b * (2 * t * (1 - t)) + c * sq(t);
}

inline double wrap(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

inline double dot(QPointF a, QPointF b)
{
    return QPointF::dotProduct(a, b);
}

inline double length(QPointF a)
{
    return std::hypot(a.x(), a.y());
}

inline QPointF unit(QPointF p)
{
    return p / std::max(1e-9, length(p));
}

inline QPointF normal(QPointF p)
{
    return {p.y(), -p.x()};
}

inline QPointF heading(double yaw)
{
    return {std::sin(yaw), std::cos(yaw)};
}

inline QPointF polar(double angle)
{
    return {std::cos(angle), std::sin(angle)};
}

struct Vec {
    double x = 0, y = 0, z = 0;

    Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }

    Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }

    Vec operator*(double k) const { return {x * k, y * k, z * k}; }

    double dot(Vec b) const { return x * b.x + y * b.y + z * b.z; }

    Vec cross(Vec b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }

    double norm() const { return std::sqrt(dot(*this)); }

    Vec normalized(Vec fallback = {0, 0, 1}) const
    {
        double n = norm();
        return n > 1e-6 ? *this * (1 / n) : fallback;
    }

    Vec reject(Vec axis) const { return *this - axis * dot(axis); }

    Vec horizontal() const { return {x, 0, z}; }

    QPointF project() const { return {x, z * viewSin - y * viewCos}; }

    double depth() const { return z * viewCos + y * viewSin; }
};

constexpr Vec up {0, 1, 0}, down {0, -1, 0}, right {1, 0, 0}, forward {0, 0, 1};

struct Basis {
    Vec x = right, y = up, z = forward;

    Vec apply(Vec p) const { return x * p.x + y * p.y + z * p.z; }

    Basis scaled(Vec s) const { return {x * s.x, y * s.y, z * s.z}; }

    Basis compose(Basis b) const { return {apply(b.x), apply(b.y), apply(b.z)}; }

    static Basis rotation(double yaw, double pitch = 0, double roll = 0)
    {
        auto a = polar(yaw), b = polar(pitch), c = polar(roll);
        Basis heading {{a.x(), 0, -a.y()}, up, {a.y(), 0, a.x()}};
        Basis tilt {right, {0, b.x(), b.y()}, {0, -b.y(), b.x()}};
        Basis bank {{c.x(), c.y(), 0}, {-c.y(), c.x(), 0}, forward};
        return heading.compose(tilt).compose(bank);
    }
};
} // namespace Cat
