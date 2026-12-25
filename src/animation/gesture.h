#pragma once
#include "geometry.h"
#include <deque>

namespace Cat {
struct Gesture {
    enum Kind { None, Soft, Hard } kind = None;

    int count = 0;
    QPointF center;
    double span = 0;
};

class Strokes
{
public:
    bool add(QPointF point, double ms);
    Gesture read(double ms) const;

private:
    struct Stroke {
        QPointF axis, center;
        double length, duration, path, start, end;
    };

    std::deque<Stroke> strokes;
    QPointF last, start, extreme;
    double since = -1, until = 0, distance = 0, path = 0;
};
} // namespace Cat
