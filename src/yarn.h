#pragma once
#include "geometry.h"
#include <QPainter>

namespace Cat {
class Yarn
{
public:
    void resize(QSizeF size, double scale, bool reset);
    void push(QPointF impulse, double up);
    void carry(QPointF destination, double dt);
    void step(double dt, bool held);

    QPointF center() const { return {pos.x(), pos.y() * viewSin - (height + radius) * viewCos}; }

    QRectF bounds() const;
    void draw(QPainter &p) const;
    QPointF pos, velocity;
    double radius = 20, height = 0;

private:
    void roll(QPointF displacement);
    double vertical = 0;
    QRectF limits;
    Basis orientation {{.8, -.6, 0}, {.36, .48, -.8}, {.48, .64, .6}};
    std::array<QPointF, 15> string;
};
} // namespace Cat
