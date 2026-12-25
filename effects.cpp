// Hand-drawn accents and lettering from Cat Cursor by Bitan Paul.
#include "painting.h"
#include <QPainterPath>
#include <vector>

namespace Cat {
namespace {
const QColor sticker(0xf6f6f3), amber(0xeab73c), ink(0x050505);

struct Letter {
    double width, angle, offset;
    QList<QPolygonF> strokes;
};

const Letter word[] = {{10.6, -7, .7, {{{.2, 10.3}, {.9, .1}, {4.7, 6.6}, {8.5, -.3}, {9.5, 10}}}},
    {6.6, 4, -.8, {{{6.3, .2}, {.5, 0}, {0, 9.8}, {6.6, 10.1}}, {{-.3, 5.1}, {5.3, 4.6}}}},
    {9.4, -3, .5,
        {{{5.4, -.2}, {1.5, .9}, {-.1, 5.2}, {1.8, 9.4}, {5.2, 10.1}, {8.8, 8}, {9.3, 4}, {7.3, .6},
            {4, .1}}}},
    {12, 6, -.3, {{{0, -.2}, {2.8, 10.1}, {6, 2.6}, {8.9, 9.8}, {12.1, -.6}}}},
    {1.2, 9, -.9, {{{.9, -.9}, {.4, 6.3}}, {{.1, 9.7}, {.4, 10}}}}};

double jitter(double t)
{
    return fract(std::sin(t * 127.1 + 3.7) * 43758.5453) * 2 - 1;
}

void lettering(QPainter &p, int count, QPointF start, double scale, double seed)
{
    for (int i = 0; i < count; ++i) {
        const Letter &letter = word[i];
        double angle = (letter.angle + 1.6 * jitter(i + seed)) * deg;
        QTransform transform;
        transform.translate(start.x() + letter.width * .5 * scale, start.y() + letter.offset * scale);
        transform.rotateRadians(angle);
        transform.scale(scale, scale);
        int j = 0;
        for (const auto &stroke : letter.strokes) {
            QPolygonF points;
            for (int k = 0; k < stroke.size(); ++k) {
                double h = i * 40 + j * 9 + k + seed;
                points << transform.map(
                    stroke[k] - QPointF(letter.width * .5, 5) + QPointF(jitter(h), jitter(h + .5)) * .32);
            }
            QPainterPath path(points.first());
            for (int k = 1; k < points.size(); ++k) {
                auto a = points[k - 1], b = points[k];
                if (i == 2) {
                    if (k + 1 < points.size())
                        path.quadTo(b, (b + points[k + 1]) * .5);
                    else
                        path.lineTo(b);
                } else
                    path.quadTo((a + b) * .5 - normal(b - a) * (.045 * jitter(i * 7 + j * 3 + k)), b);
            }
            p.strokePath(path, roundPen(ink, (2.45 + .35 * jitter(i * 3 + j)) * scale));
            ++j;
        }
        start.rx() += (letter.width + 3.1) * scale;
    }
}

void bubble(QPainter &p, QPointF center, double w, double h, double scale, double seed, double noise,
    double overlap, double width)
{
    bool large = w > 9 * scale;
    int n = large ? 64 : 24;
    auto position = [&](double t) {
        double a = 1
            + noise
                * (std::sin(2 * t + seed) * .5 + std::sin(3 * t + seed * 1.7) * .35
                    + std::sin(5 * t + seed * 2.3) * .18);
        auto curve = [&](double v) { return std::copysign(std::pow(std::abs(v), large ? .86 : 1.), v); };
        return QPointF(w * curve(std::cos(t)), h * curve(std::sin(t))) * a;
    };
    auto radius = [&](double t) {
        return width * .5 * (.8 + .3 * std::sin(t * 9 + seed) * std::sin(t * 4 + 1))
            * (.45 + .55 * smooth(0, .09, std::min(t, 1 - t)));
    };
    QPolygonF body, edge;
    for (int i = 0; i <= n; ++i) {
        double t = double(i) / n;
        if (i < n) body << center + position(-2.2 + t * tau);
        double k = 1 + noise * 1.5 * (smooth(.8, 1, t) - smooth(.86, 1, 1 - t) * .5);
        edge << center + position(-2.2 + t * (tau + overlap)) * k;
    }
    QPainterPath path;
    path.addPolygon(body);
    path.closeSubpath();
    p.fillPath(path, Qt::white);
    if (!large) p.strokePath(path, roundPen(Qt::white, width + 3 * scale));
    QPolygonF outline;
    for (int i = 0; i <= n; ++i) {
        auto t = edge[std::min(n, i + 1)] - edge[std::max(0, i - 1)];
        auto d = normal(unit(t)) * radius(double(i) / n);
        outline.append(edge[i] - d);
        outline.prepend(edge[i] + d);
    }
    path.clear();
    path.addPolygon(outline);
    path.closeSubpath();
    p.fillPath(path, ink);
    for (int i : {0, 1}) {
        path.clear();
        path.addEllipse(edge[i * n], radius(i), radius(i));
        p.fillPath(path, ink);
    }
}

void meow(QPainter &p, const Rig &rig, QRectF view)
{
    double loud = clamp(rig.pose[FxLoud]), amount = clamp(rig.pose[FxMeow]), seed = rig.pose[FxBoil] * 31;
    int count = loud > .5 ? 5 : 4;
    double scale = mix(.72, 1., loud) * mix(.35, 1., amount), width = -3.1;
    for (int i = 0; i < count; ++i)
        width += word[i].width + 3.1;
    double w = (width * .5 + 10.5) * scale, h = 13.6 * scale;
    QPointF head = rig.head.project();
    double dir = clamp(rig.headAxes.z.x / .8 * 1.5, -1, 1);
    double x = head.x() + dir * 24, y = head.y() - 53.5 - 4 * loud;
    if (view.width() > 2 * w + 10) x = clamp(x, view.left() + w + 5, view.right() - w - 5);
    if (view.height() > h + 4.5) y = clamp(y, view.top() + h + 4.5, view.bottom());
    p.setOpacity(smooth(.05, .4, amount));
    double target = head.x() + dir * 5, anchor = x + clamp((target - x) * .55, -w * .62, w * .62);
    double base = y + h * std::sqrt(1 - sq((anchor - x) / w)) + 1.2 * scale,
           delta = clamp(target - anchor, -8, 8) * scale;
    bubble(p, {anchor + delta * .35, base + 4.6 * scale}, 3.9 * scale, 3 * scale, scale, 1.3 + seed, .1, .4,
        1.7 * scale);
    bubble(p, {anchor + delta, base + 11.2 * scale}, 2.2 * scale, 1.8 * scale, scale, 4.1 + seed, .1, .4,
        1.4 * scale);
    bubble(p, {x, y}, w, h, scale, .6 + seed * .4, .045, .3, 3 * scale);
    lettering(p, count, {x - width * .5 * scale, y}, scale, seed);
}
} // namespace

void drawEffects(QPainter &p, const Rig &r, bool front, QRectF view)
{
    const auto &fx = r.pose;
    double phase = fract(fx[FxPhase]);
    QPointF head = r.head.project();
    p.save();
    if (double stars = fx[FxStars]; stars > .01) {
        double radius = 24 * (.7 + .3 * stars);
        std::array<Vec, 5> orbit;
        for (int i = 0; i < 5; ++i) {
            double a = (i / 5. + phase) * tau;
            orbit[i] = r.head + Vec {radius * std::cos(a), 40 + 1.5 * std::sin(2 * a), radius * std::sin(a)};
        }
        std::sort(orbit.begin(), orbit.end(), [](Vec a, Vec b) { return a.z < b.z; });
        for (auto v : orbit) {
            if ((v.z >= r.head.z) != front) continue;
            double size = 4.1 * (.85 + .15 * (v.z - r.head.z) / radius) * mix(.4, 1., stars);
            QPolygonF star;
            for (int j = 0; j < 10; ++j)
                star << v.project() + polar(-pi * .5 + j * pi / 5) * (j % 2 ? size * .52 : size);
            QPainterPath path;
            path.addPolygon(star);
            path.closeSubpath();
            p.setOpacity(clamp(stars * 1.5));
            p.strokePath(path, roundPen(sticker, 2.6));
            p.fillPath(path, amber);
        }
    }
    if (front)
        for (int i = 0; i < 3; ++i) {
            double t = fract(phase + i / 3.);
            double sleepy = smooth(0, .18, t) * (1 - smooth(.72, 1, t)) * fx[FxZzz];
            if (sleepy >= .02) {
                double size = mix(2.4, 5.4, t);
                p.save();
                p.setOpacity(sleepy);
                p.translate(head + QPointF(17 + t * 17 + std::sin(t * 7) * 2.2, -20 - t * 30));
                p.rotate((-.14 + .1 * std::sin(t * 6)) / deg);
                QPainterPath path;
                path.moveTo(-size * .8, -size);
                path.lineTo(size * .8, -size);
                path.lineTo(-size * .8, size);
                path.lineTo(size * .8, size);
                double w = mix(1.5, 2.2, t);
                p.strokePath(path, roundPen(sticker, w + 2.6));
                p.strokePath(path, roundPen(QColor(0x3a3a3a), w));
                p.restore();
            }
            double hearts = smooth(0, .15, t) * (1 - smooth(.7, 1, t)) * fx[FxHearts];
            if (hearts >= .02) {
                double size = mix(2.6, 4.8, smooth(0, .5, t));
                p.save();
                p.setOpacity(hearts);
                p.translate(head
                    + QPointF((i == 1 ? -1 : 1) * (22 + 9 * t + 2.5 * std::sin(t * 9 + i)), -14 - t * 32));
                p.rotate(.16 * std::sin(t * 8 + i) / deg);
                p.scale(size, size);
                QPainterPath path;
                path.moveTo(0, 1);
                path.cubicTo(-1.5, -.05, -1.15, -1.15, -.5, -1.05);
                path.cubicTo(-.2, -1, 0, -.75, 0, -.5);
                path.cubicTo(0, -.75, .2, -1, .5, -1.05);
                path.cubicTo(1.15, -1.15, 1.5, -.05, 0, 1);
                path.closeSubpath();
                p.strokePath(path, roundPen(sticker, 2.6 / size));
                p.fillPath(path, amber);
                p.restore();
            }
        }
    if (front && fx[FxMeow] > .01) meow(p, r, view);
    if (!front && fx[FxPurr] > .01) {
        double y = mix(r.chest, r.head, .15).project().y();
        double left = std::min({r.pelvis.x - 17, r.chest.x - 18, head.x() - 24});
        double right = std::max({r.pelvis.x + 17, r.chest.x + 18, head.x() + 24});
        for (int side : {-1, 1})
            for (int i = 0; i < 3; ++i) {
                double t = fract(phase * 2 + i / 3.), size = 29 + t * 11,
                       opacity = smooth(0, .25, t) * (1 - smooth(.55, 1, t)) * fx[FxPurr];
                if (opacity < .02) continue;
                QRectF rect((side > 0 ? right - 24 : left + 24) - size, y - size, 2 * size, 2 * size);
                QPainterPath path;
                path.arcMoveTo(rect, (side > 0 ? .3 : .3 - pi) / deg);
                path.arcTo(rect, (side > 0 ? .3 : .3 - pi) / deg, -.6 / deg);
                p.setOpacity(opacity);
                p.strokePath(path, roundPen(QColor(0x8d8d8d), 1.5));
            }
    }
    Vec heading = r.body.z;
    if ((heading.z > .1) == front) {
        bool both = fx[FxImpactL] > .01 && fx[FxImpactR] > .01;
        for (int i = 0; i < (both ? 1 : 2); ++i) {
            double a = both ? std::max(fx[FxImpactL], fx[FxImpactR]) : fx[FxImpactL + i];
            if (a < .01) continue;
            auto foot = both ? mix(r.limbs[0].foot, r.limbs[1].foot, .5) : r.limbs[i].foot;
            foot.y = fx[RootY];
            double radius = (both ? 17 : 11) + (1 - a) * 7, size = (3 + 5 * a) * (both ? 1.15 : 1);
            QPainterPath path;
            for (int j = -2; j <= 2; ++j) {
                double angle = std::atan2(heading.x, heading.z) + j * .62;
                Vec v {std::sin(angle), 0, std::cos(angle)};
                path.moveTo((foot + v * radius).project());
                path.lineTo((foot + v * (radius + size * (j % 2 ? .6 : 1))).project());
            }
            p.setOpacity(clamp(a * 1.8));
            p.strokePath(path, roundPen(sticker, 4.4));
            p.strokePath(path, roundPen(QColor(0x2b2b2b), 2));
        }
    }
    p.restore();
}
} // namespace Cat
