// Surface markings and facial projection adapted from Bitan Paul's Cat Cursor.
#include "painting.h"
#include "surface.h"

namespace Cat {
namespace {
struct Mark {
    Vec point, normal, tangent;
};

struct Sample {
    Mark mark;
    double t, distance;
    int hidden;
};

// Split painted stripes at occluding limbs and taper their visible ends.
template <class SampleAt>
void stripe(QPainterPath &path, const Surface &surface, SampleAt at, double width, int count,
    double tolerance, bool taper = true)
{
    auto sampleAt = [&](double t) {
        auto mark = at(t);
        Vec p = mark.point;
        int hidden = mark.normal.depth() < -.12                    ? 1
            : surface.depthAt(p.project()) > p.depth() + tolerance ? 2
                                                                   : 0;
        return Sample {mark, t, 0, hidden};
    };
    auto boundary = [&](Sample inside, Sample outside) {
        for (int i = 0; i < 4; ++i) {
            auto m = sampleAt((inside.t + outside.t) / 2);
            (m.hidden ? outside : inside) = m;
        }
        return std::make_pair(inside, outside.hidden == 2);
    };
    std::vector<Sample> run;
    bool cutStart = false;
    auto finish = [&](bool cutEnd) {
        if (run.size() < 2) return;
        for (size_t i = 1; i < run.size(); ++i)
            run[i].distance
                = run[i - 1].distance + length((run[i].mark.point - run[i - 1].mark.point).project());
        double total = run.back().distance, weight = smooth(width * 1.4, width * 4, total);
        if (weight <= .05) return;
        QPolygonF upper, lower;
        for (const auto &s : run) {
            double w = width * weight;
            if (taper) {
                w *= std::pow(std::max(0., 1 - sq(s.t)), .6);
                if (cutStart) w *= std::sqrt(clamp(s.distance / (width * 4)));
                if (cutEnd) w *= std::sqrt(clamp((total - s.distance) / (width * 4)));
            }
            upper << (s.mark.point + s.mark.tangent * w).project();
            lower << (s.mark.point - s.mark.tangent * w).project();
        }
        auto edge = [&](const QPolygonF &points) {
            for (int j = 1; j < points.size(); ++j)
                path.quadTo(points[j - 1], (points[j - 1] + points[j]) * .5);
            path.lineTo(points.last());
        };
        path.moveTo(upper.first());
        edge(upper);
        std::reverse(lower.begin(), lower.end());
        path.lineTo(lower.first());
        edge(lower);
        path.closeSubpath();
    };
    Sample previous {};
    for (int i = 0; i <= count; ++i) {
        auto s = sampleAt(i * 2. / count - 1);
        if (i && bool(previous.hidden) != bool(s.hidden)) {
            auto [point, cut] = s.hidden ? boundary(previous, s) : boundary(s, previous);
            if (point.t != (s.hidden ? previous.t : s.t)) run.push_back(point);
            if (s.hidden) {
                finish(cut);
                run.clear();
            } else
                cutStart = cut;
        }
        if (!s.hidden) run.push_back(s);
        previous = s;
    }
    finish(false);
}

Vec skullNormal(Vec v)
{
    return {v.x / sq(26), v.y / sq(20), v.z / sq(21.5)};
}

void stripes(QPainter &p, const Surface &s)
{
    const Rig &r = s.rig;
    const QColor color(0xc55f14);
    QPainterPath path;
    path.setFillRule(Qt::WindingFill);
    auto band = [](Vec center, Vec axis, Vec reference, double radius, double angle) {
        Vec start = reference.reject(axis).normalized(up), across = axis.cross(start);
        return [=](double t) {
            Vec n = start * std::cos(t * angle) + across * std::sin(t * angle);
            return Mark {center + n * radius, n, axis};
        };
    };
    auto ring = [&](const Sweep &sweep, double t, Vec dir, double angle, double width, bool torso) {
        auto arc = band(sweep.at(t), sweep.tangent(clamp(t)), dir, sweep.radius(t), angle);
        stripe(path, s, arc, width, torso ? (s.detailed ? 28 : 16) : 10, torso ? 4 : 2.5);
    };
    const Vec back = r.body.apply(r.back);
    for (auto [t, a, w] : {Vec {-.02, 1.5, 1.9}, Vec {.24, 1.95, 2.1}, Vec {.49, 1.5, 2.1},
             Vec {.74, 1.95, 2.1}, Vec {.98, 1.45, 1.9}})
        ring(s.spine, t, back, a, w, true);
    for (int i = 0; i < 4; ++i)
        for (double t : {.56, .86})
            ring(s.legs[i], t, r.body.apply({i % 2 ? -1. : 1., 0, .35}), 1.35, 1.35, false);
    auto tail = [&](double u) {
        int k = std::min(11, int(u));
        return mix(r.tail[k], r.tail[k + 1], u - k);
    };
    for (double t : {2.5, 4.7, 6.9, 9.1}) {
        Vec axis = (r.tail[int(t) + 1] - r.tail[int(t)]).normalized(up);
        stripe(path, s, band(tail(t), axis, {0, viewSin, viewCos}, Rig::tailRadius(t), 1.75), 1.25, 10, 2,
            false);
    }
    p.fillPath(path, color);
    if (s.depthAt(r.tail.back().project(), 1 << Tail) < r.tail.back().depth() + 1) {
        path.clear();
        for (double t : {10.9, 11.4, 12.}) {
            double radius = Rig::tailRadius(t) + .9;
            path.addEllipse(tail(t).project(), radius, radius);
        }
        p.fillPath(path, color);
    }
    const auto &h = r.headAxes;
    Basis axes {h.x.normalized(), h.y.normalized(), h.z.normalized()};
    auto forehead = [&](double x, double y, double x2, double y2, double w, int count) {
        auto point = [&](double t) {
            double a = mix(x, x2, t), b = mix(y, y2, t);
            Vec v {26 * std::sin(a), 20 * std::cos(a) * std::sin(b), 21.5 * std::cos(a) * std::cos(b)};
            return Mark {r.headPoint(v), axes.apply(skullNormal(v)).normalized(), {}};
        };
        stripe(
            path, s,
            [&](double t) {
                t = (t + 1) * .5;
                Mark m = point(t);
                m.tangent = (point(t + .03).point - m.point).cross(m.normal).normalized();
                return m;
            },
            w, count, 1.2);
    };
    path.clear();
    for (int i : {1, -1}) {
        forehead(i * .98, .02, i * 1.5, -.25, 1.25, 8);
        forehead(i * .94, -.42, i * 1.42, -.95, 1.2, 8);
        forehead(i * .36, 1.85, i * .42, 2.75, 1.5, 10);
    }
    forehead(0, 1.75, 0, 2.95, 1.7, 12);
    p.fillPath(path, color);
    double alpha = 1 - clamp(r.pose[SpinnerAlpha]);
    if (alpha > .01) {
        path.clear();
        forehead(0, .62, 0, 1.6, 1.7, 12);
        for (int i : {1, -1})
            forehead(i * .27, .68, i * .3, 1.5, 1.5, 12);
        p.setOpacity(alpha);
        p.fillPath(path, color);
    }
}

struct Feature {
    QPointF point;
    double facing;
    bool visible;
};

Vec onSkull(Vec v)
{
    return v * (1 / std::sqrt(v.dot(skullNormal(v))));
}

auto featureMap(const Surface &s, double az, double el, double bias = .3)
{
    Vec origin = onSkull({std::sin(az) * std::cos(el), std::sin(el), std::cos(az) * std::cos(el)});
    Vec n = skullNormal(origin).normalized();
    Vec x = up.cross(n).normalized(right), y = n.cross(x);
    return [=, &s](double u, double v) {
        Vec pos = onSkull(origin + x * u + y * v), world = s.rig.headPoint(pos);
        double f = s.rig.headAxes.apply(skullNormal(pos).normalized()).depth() / .8;
        auto point = world.project();
        return Feature {point, f, f > .06 && s.depthAt(point, 1 << Skull) < world.depth() + bias};
    };
}

void eyeLine(
    QPainter &p, const std::vector<Feature> &points, bool closed, QColor color, double width, double minWidth)
{
    int visible = 0, start = 0, count = int(points.size());
    double sum = 0;
    for (int i = 0; i < count; ++i) {
        if (points[i].visible) {
            ++visible;
            sum += points[i].facing;
        } else if (closed)
            start = i;
    }
    if (visible < 2) return;
    QPainterPath path;
    bool penDown = false;
    for (int i = 0; i < count; ++i) {
        auto &v = points[(i + start) % count];
        if (v.visible) {
            if (penDown)
                path.lineTo(v.point);
            else
                path.moveTo(v.point);
        }
        penDown = v.visible;
    }
    if (closed && visible == count) path.closeSubpath();
    p.strokePath(
        path, roundPen(color, std::max(minWidth, width * (.45 + .55 * clamp(sum / visible * 1.15)))));
}

void fillPoints(QPainter &p, const std::vector<Feature> &points, QColor color, int minimum = 3)
{
    QPolygonF visible;
    for (auto &v : points)
        if (v.visible) visible << v.point;
    if (visible.size() < minimum) return;
    QPainterPath path;
    path.addPolygon(visible);
    path.closeSubpath();
    p.fillPath(path, color);
}

void eyes(QPainter &p, const Surface &s, double pixelScale, bool orange)
{
    const auto &pose = s.rig.pose;
    double open = clamp(pose[EyesOpen], 0, 1.25), happy = clamp(pose[EyesHappy]),
           dizzy = clamp(pose[EyesDizzy]);
    double lid = std::max(happy, 1 - smooth(.3, .55, open));
    QColor color = orange ? QColor((lid > .5 || dizzy > .5) ? 0x4a1f06 : 0xfff3d6) : QColor(0xeab73c);
    for (int side : {1, -1}) {
        auto eye = featureMap(
            s, side * .485 + clamp(pose[EyesLookX], -1, 1) * .09, .12 + clamp(pose[EyesLookY], -1, 1) * .09);
        double alpha = smooth(.08, .26, eye(0, 0).facing);
        if (alpha <= 0) continue;
        p.setOpacity(alpha);
        std::vector<Feature> points;
        if (dizzy > .5) {
            int n = s.detailed ? 44 : 30;
            for (int i = 0; i <= n; ++i) {
                double t = double(i) / n;
                QPointF v = polar(t * tau * 2.15 + pose[EyesPhase] * side) * (6.1 * (.06 + .94 * t));
                points.push_back(eye(v.x() * side, v.y()));
            }
            eyeLine(p, points, false, color, 1.5 * .92, .95 / pixelScale);
            continue;
        }
        const double radius = 5.6 * mix(1., .75, dizzy * 2), a = clamp(open);
        double top = a > .12 ? mix(.3, 1., (a - .12) / .88) : mix(-.5, .3, a / .12);
        double bottom = mix(-.5, -1., clamp(a / .3));
        double tilt = .16 * smooth(0, .3, a) * (1 - smooth(.45, .95, a)) * (1 - happy) * side;
        if (open > 1) {
            top = open;
            bottom = -open;
        }
        top = mix(top, .62, happy);
        bottom = mix(bottom, .62, happy);
        double offset = mix(1.2 * (1 - a), -2., happy);
        int n = s.detailed ? 40 : 26;
        for (int i = 0; i < n; ++i) {
            auto v = polar(tau * i / n);
            points.push_back(eye(v.x() * radius * mix(1., 1.04, std::max(happy, 1 - a)),
                offset + radius * v.y() * (v.y() > 0 ? top - tilt * v.x() : -bottom)));
        }
        if (orange && lid <= .5) fillPoints(p, points, QColor(0x1d0d04), 6);
        eyeLine(p, points, true, color, 1.5 * mix(1., 1.12, happy), .95 / pixelScale);
    }
    p.setOpacity(1);
}

void mouth(QPainter &p, const Surface &s, bool orange)
{
    double open = clamp(s.rig.pose[MouthOpen], 0, 1.15);
    if (open <= .03) return;
    auto at = featureMap(s, 0, -.3, .6);
    double alpha = smooth(.06, .24, at(0, 0).facing);
    if (alpha <= 0) return;
    p.setOpacity(alpha);
    double w = mix(2.8, 8., std::sqrt(clamp(open))), h = 12.5 * open, y = 3.2 - 1.6 * open;
    int n = s.detailed ? 36 : 22;
    std::vector<Feature> lip, tongue;
    for (int i = 0; i < n; ++i) {
        auto v = polar(i * tau / n);
        lip.push_back(
            at(v.x() * w * (v.y() < 0 ? 1 - .1 * sq(v.y()) : 1), y + v.y() * (v.y() > 0 ? 2.2 * open : h)));
        tongue.push_back(at(v.x() * w * .62, y - h * .72 + v.y() * h * (v.y() > 0 ? .26 : .2)));
    }
    fillPoints(p, lip, QColor(orange ? 0x6b1420 : 0xa32a38));
    fillPoints(p, tongue, QColor(0xf2878c));
    if (open > .35)
        for (int i : {1, -1})
            fillPoints(p,
                {at(i * w * .74, 3.2 - .5 * open), at(i * w * .34, 3.2 + .3 * open),
                    at(i * w * .52, 3.2 - 4.2 * open)},
                Qt::white);
    p.setOpacity(1);
}

void spinner(QPainter &p, const Surface &s, bool orange)
{
    const auto &pose = s.rig.pose;
    double alpha = clamp(pose[SpinnerAlpha]) * smooth(-.5, -.15, s.rig.headAxes.z.depth());
    if (alpha <= .01) return;
    auto at = featureMap(s, 0, .99, 5);
    for (int i = 0; i < 8; ++i) {
        QPointF v = polar(i * tau / 8);
        auto spoke = [&](double u, double w) { return at(-v.y() * u - v.x() * w, v.x() * u - v.y() * w); };
        auto mid = spoke(7.4, 0);
        double opacity = mid.visible ? smooth(.16, .42, mid.facing) : 0;
        if (opacity < .02) continue;
        double fade = smooth(.12, .98, fract(pose[SpinnerPhase] - i / 8.));
        auto channel = [&](int end) { return qRound(mix(255., orange ? double(end) : 62., fade)); };
        QPainterPath path;
        for (int j = 0; j < 14; ++j) {
            int side = j < 7 ? 1 : -1;
            auto d = polar((j % 7) / 6. * pi - side * pi / 2) * 1.75;
            auto point = spoke(7.4 + side * .95 + d.x(), d.y()).point;
            if (j)
                path.lineTo(point);
            else
                path.moveTo(point);
        }
        path.closeSubpath();
        p.fillPath(path, QColor(channel(190), channel(92), channel(20), qRound(255 * alpha * opacity)));
    }
}

} // namespace

void paintCat(QPainter &p, const Pose &pose, QPointF origin, double scale, bool orange, QRectF viewport)
{
    const double pixelScale = scale * p.device()->devicePixelRatioF();
    Rig rig(pose);
    Surface s(rig, pixelScale);
    QRectF view((viewport.topLeft() - origin) / scale, viewport.size() / scale);
    p.save();
    p.translate(origin);
    p.scale(scale, scale);
    s.shadow(p);
    drawEffects(p, rig, false, view);
    s.build();
    p.fillPath(s.shape(3.1, 6), QColor(0xf6f6f3));
    auto body = s.shape(0, 1);
    p.fillPath(body, QColor(orange ? 0xee8e35 : 0x050505));
    if (orange) {
        p.save();
        p.setClipPath(body);
        stripes(p, s);
        p.restore();
    }
    eyes(p, s, pixelScale, orange);
    mouth(p, s, orange);
    spinner(p, s, orange);
    p.fillPath(s.rims(), QColor(orange ? 0xb4520f : 0x414141));
    drawEffects(p, rig, true, view);
    p.restore();
}
} // namespace Cat
