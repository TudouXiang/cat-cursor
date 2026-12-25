// Cat Cursor by Bitan Paul · https://cat-cursor-xi.vercel.app/
#include "yarn.h"
#include "render/painting.h"
#include <QPainterPath>
#include <vector>

namespace Cat {
namespace {
auto windings()
{
    std::vector<std::vector<Vec>> result;
    for (int axis = 0; axis < 3; ++axis)
        for (int side : {1, -1})
            for (int line = -2; line <= 2; ++line) {
                int other = (axis + 1) % 3, third = 3 - axis - other;
                double offset = line * .27, rad = std::sqrt(1 - sq(offset));
                std::vector<Vec> curve;
                for (int k = -9; k <= 9; ++k) {
                    double angle = k / 9. * .86;
                    double a[3];
                    a[other] = offset;
                    a[axis] = side * rad * std::cos(angle);
                    a[third] = rad * std::sin(angle);
                    if (std::abs(a[axis]) >= std::max(std::abs(offset), std::abs(a[third])) - .03)
                        curve.push_back({a[0], a[1], a[2]});
                }
                if (curve.size() > 1) result.push_back(std::move(curve));
            }
    return result;
}

QPointF project(QPointF v)
{
    return {v.x(), v.y() * viewSin};
}
} // namespace

void Yarn::resize(QSizeF size, double scale, bool reset)
{
    radius = 17 * scale;
    double k = radius + 8;
    limits = QRectF(QPointF(k, k * 1.2 / viewSin),
        QPointF(std::max(k, size.width() - k - radius * .4),
            std::max(k * 1.2, size.height() - radius * .6) / viewSin));
    if (reset) {
        velocity = {};
        vertical = height = 0;
        bool small = size.width() < 560;
        pos = {size.width() * (small ? .8 : .74), size.height() * (small ? .88 : .78) / viewSin};
        for (size_t i = 0; i < string.size(); ++i)
            string[i] = pos + QPointF((1 + i) * .2, .5 + std::sin(i * .62) * .42) * radius;
    }
    pos = {clamp(pos.x(), limits.left(), limits.right()), clamp(pos.y(), limits.top(), limits.bottom())};
}

void Yarn::roll(QPointF delta)
{
    double d = length(delta);
    if (d < .0001) return;
    QPointF axis = normal(delta) / d;
    double c = std::cos(d / radius), s = std::sin(d / radius), x = axis.x(), z = axis.y(),
           xz = x * z * (1 - c);
    Basis turn {{(1 - c) * x * x + c, s * z, xz}, {-s * z, c, s * x}, {xz, -s * x, (1 - c) * z * z + c}};
    orientation = turn.compose(orientation);
}

void Yarn::push(QPointF impulse, double up)
{
    velocity += impulse;
    vertical = std::max(vertical, up);
    if (length(velocity) > 1500) velocity = unit(velocity) * 1500;
}

void Yarn::carry(QPointF destination, double dt)
{
    QPointF d = destination - pos;
    pos = destination;
    height = vertical = 0;
    roll(d);
    velocity = mix(velocity, d / std::max(dt, .004), 1 - std::exp(-dt / .06));
}

void Yarn::step(double dt, bool held)
{
    if (!held) {
        double speed = length(velocity);
        auto correct = [&](double &x, double &v, double min, double max) {
            double error = clamp(x, min, max) - x;
            if (!error) return;
            x += error * (std::abs(error) < .5 ? 1 : 1 - std::exp(-dt / .09));
            v = 0;
        };
        correct(pos.rx(), velocity.rx(), limits.left(), limits.right());
        correct(pos.ry(), velocity.ry(), limits.top(), limits.bottom());
        if (speed > 0) {
            velocity *= std::max(0., speed * std::exp(-1.05 * dt) - 46 * dt) / speed;
            pos += velocity * dt;
            roll(velocity * dt);
            auto bounce = [](double &x, double &v, double min, double max) {
                if ((x < min && v < 0) || (x > max && v > 0)) {
                    x = clamp(x, min, max);
                    v *= -.72;
                }
            };
            bounce(pos.rx(), velocity.rx(), limits.left(), limits.right());
            bounce(pos.ry(), velocity.ry(), limits.top(), limits.bottom());
        }
    }
    if (height > 0 || vertical > 0) {
        vertical -= 1500 * dt;
        height += vertical * dt;
        if (height <= 0) {
            height = 0;
            vertical = vertical < -90 ? -vertical * .42 : 0;
        }
    }
    QPointF anchor = pos;
    double slack = radius * .55;
    for (size_t i = 0; i < string.size(); ++i) {
        auto d = string[i] - anchor;
        double distance = length(d);
        if (distance > slack) {
            double sway = std::min(distance - slack, slack) * .5 * std::sin(i * .75);
            string[i] = anchor + (d * slack - normal(d) * sway) / distance;
        }
        anchor = string[i];
        slack = radius * .24;
    }
}

QRectF Yarn::bounds() const
{
    auto base = project(pos);
    QRectF box(base - QPointF(radius * 1.5, (height + radius * 2) * viewCos + 8),
        base + QPointF(radius * 2 + height * .4, radius * 1.3));
    for (auto v : string) {
        box.setLeft(std::min(box.left(), v.x()));
        box.setRight(std::max(box.right(), v.x()));
        box.setTop(std::min(box.top(), v.y() * viewSin));
        box.setBottom(std::max(box.bottom(), v.y() * viewSin));
    }
    return box.adjusted(-8, -8, 8, 8);
}

void Yarn::draw(QPainter &p) const
{
    static const auto threads = windings();
    const QColor outline(0xf6f6f3), gold(0xe9b53a);
    QPointF shadow = project(pos) + QPointF(radius * .5 + height * .34, radius * .1 + height * .08);
    for (int i = 0; i < 6; ++i) {
        double size = radius * (1.22 - i * .12);
        QPainterPath shade;
        shade.addEllipse(shadow, size, size * viewSin);
        p.fillPath(shade, QColor(0, 0, 0, 8));
    }
    auto point = [&](int i) { return project(string[i]) - QPointF(0, 1.5); };
    QPainterPath tail(project(pos) - QPointF(0, 2));
    for (int i = 0; i < int(string.size()) - 1; ++i)
        tail.quadTo(point(i), (point(i) + point(i + 1)) * .5);
    tail.lineTo(point(int(string.size()) - 1));
    p.strokePath(tail, roundPen(outline, radius * .135 + 5));
    QPainterPath ball;
    ball.addEllipse(center(), radius + 3.4, radius + 3.4);
    p.fillPath(ball, outline);
    p.strokePath(tail, roundPen(gold, radius * .135));
    ball.clear();
    ball.addEllipse(center(), radius, radius);
    p.fillPath(ball, gold);
    p.save();
    p.setClipPath(ball);
    QPainterPath path;
    for (const auto &thread : threads) {
        bool connected = false;
        for (auto point : thread) {
            Vec v = orientation.apply(point);
            if (v.depth() < 0) {
                connected = false;
                continue;
            }
            auto xy = center() + v.project() * radius;
            if (connected)
                path.lineTo(xy);
            else
                path.moveTo(xy);
            connected = true;
        }
    }
    p.strokePath(path, roundPen(QColor(0xb98717), std::max(1.3, radius * .085)));
    p.restore();
}
} // namespace Cat
