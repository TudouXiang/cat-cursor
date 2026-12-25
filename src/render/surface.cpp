// Continuous silhouette and depth sampling from Cat Cursor by Bitan Paul.
// https://cat-cursor-xi.vercel.app/
#include "surface.h"
#include <utility>

namespace Cat {
namespace {
constexpr int directions = 48;
const auto normals = [] {
    std::array<QPointF, directions> v;
    for (int i = 0; i < directions; ++i)
        v[i] = polar(i * tau / directions);
    return v;
}();

struct Covariance {
    double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;

    void add(Vec v, double weight = 1)
    {
        xx += v.x * v.x * weight;
        xy += v.x * v.y * weight;
        xz += v.x * v.z * weight;
        yy += v.y * v.y * weight;
        yz += v.y * v.z * weight;
        zz += v.z * v.z * weight;
    }

    explicit Covariance(Basis axes)
    {
        add(axes.x);
        add(axes.y);
        add(axes.z);
    }

    void flatten(double room)
    {
        if (room >= std::sqrt(yy)) return;
        double t = std::max(.3, room / std::sqrt(yy)), expand = std::pow(t, -.22);
        xy *= t * expand;
        yz *= t * expand;
        yy *= t * t;
        xx *= sq(expand);
        xz *= sq(expand);
        zz *= sq(expand);
    }
};

// Project each ellipsoid and retain the conditional front depth over its ellipse.
Blob project(Part part, Vec center, Covariance m)
{
    Blob b {};
    b.part = part;
    b.center = center.project();
    b.depth = center.depth();
    b.height = center.y;
    const double s = viewSin, c = viewCos;
    const double xx = m.xx, xy = m.xz * s - m.xy * c, yy = m.zz * s * s - 2 * m.yz * s * c + m.yy * c * c;
    b.shape = {xx, xy, yy};
    double det = std::max(xx * yy - xy * xy, 1e-6);
    b.inverse = {yy / det, -xy / det, xx / det};
    QPointF cross {m.xz * c + m.xy * s, (m.zz - m.yy) * s * c + m.yz * (s * s - c * c)};
    b.slope = b.inverse.apply(cross);
    b.variance = std::max(0., m.zz * c * c + 2 * m.yz * s * c + m.yy * s * s - dot(b.slope, cross));
    b.radius = std::sqrt((xx + yy) * .5);
    const double attenuation = std::exp(-std::max(0., center.y) / 34);
    double dx = .34 * attenuation, dz = .13 * attenuation;
    b.shade = QPointF(center.x, center.z) + QPointF(.34, .13) * (34 * (1 - attenuation));
    b.shadow = {m.xx + 2 * dx * m.xy + dx * dx * m.yy, m.xz + dx * m.yz + dz * m.xy + dx * dz * m.yy,
        m.zz + 2 * dz * m.yz + dz * dz * m.yy};
    auto [a, h, d] = b.shadow;
    b.shadeLimit
        = std::sqrt(std::max(0., (a + d) * .5 + (part >= LeftEar ? 1 : -1) * std::hypot((a - d) * .5, h)));
    return b;
}

double smoothMin(double a, double b, double radius)
{
    double overlap = radius - std::abs(a - b);
    return std::min(a, b) - (overlap > 0 ? sq(overlap) / (4 * radius) : 0);
}
} // namespace

Surface::Surface(const Rig &r, double scale)
    : rig(r)
    , detailed(scale > 3)
    , scale(scale)
    , step(detailed ? .55 : clamp(3.2 / scale, 1, 1.25))
    , stride(detailed ? 1 : 2)
{
    blobs.reserve(112);
    double u = r.upright, k = clamp(std::pow(28 / std::max(r.spineLength, 8.), .25), .93, 1.13);
    spine = {r.pelvis, r.mid, r.chest, mix(14.8, 19., u) * k, mix(14.4, 19., u) * k, mix(14.6, 16.4, u) * k};
    for (int i = 0; i < 4; ++i) {
        const auto &limb = r.limbs[i];
        legs[i]
            = {mix(limb.hip, i < 2 ? r.chest : r.pelvis, .22), limb.knee * 1.7 - (limb.hip + limb.paw) * .35,
                limb.paw, i < 2 ? 7.4 : mix(8.6, 12., u), i < 2 ? 6.4 : mix(7.2, 9.5, u), 5.1};
    }
    assemble(false);
}

void Surface::assemble(bool fine)
{
    blobs.clear();
    groups.clear();
    auto ball = [&](Part part, Vec p, double radius) {
        Covariance cov(rig.body.scaled({radius, radius, radius}));
        if (part != Tail) cov.flatten(p.y - rig.pose[RootY]);
        blobs.push_back(project(part, p, cov));
    };
    auto sweep = [&](Part part, const Sweep &s, int n) {
        for (int i = 0; i <= n; ++i) {
            double t = double(i) / n;
            ball(part, s.at(t), s.radius(t));
        }
    };
    auto end = [&] { return int(blobs.size()) - 1; };
    sweep(Torso, spine, fine ? 10 : 5);
    chestIndex = end();
    int neckSteps = fine ? 8 : 3;
    for (int i = 1; i <= neckSteps; ++i) {
        double t = double(i) / neckSteps;
        ball(Torso, quad(rig.chest, rig.neckControl, rig.head, t),
            mix(spine.end, mix(10.6, 12.6, rig.upright), std::sqrt(t)));
    }
    groups.push_back({Torso, 0, end()});
    for (int i = 0; i < 4; ++i) {
        const auto &leg = rig.limbs[i];
        int first = end() + 1;
        Part part = Part(ForeLeft + i);
        sweep(part, legs[i], fine ? 8 : 4);
        Covariance foot(rig.body.scaled({4.5, 4.5, 4.5}));
        foot.add(rig.body.apply(leg.direction), 49 - sq(4.5));
        foot.add(rig.body.apply(up.cross(leg.direction).normalized(right)), sq(5.2) - sq(4.5));
        foot.flatten(leg.foot.y - rig.pose[RootY]);
        blobs.push_back(project(part, leg.foot, foot));
        groups.push_back({part, first, end()});
        paws[i] = end();
    }
    int first = end() + 1;
    const auto &tail = rig.tail;
    for (int i = 0; i <= 12; ++i) {
        ball(Tail, tail[i], Rig::tailRadius(i));
        if (fine && i < 12) {
            auto mid = ((tail[i] + tail[i + 1]) * 9 - tail[std::max(0, i - 1)] - tail[std::min(12, i + 2)])
                * (1. / 16);
            ball(Tail, mid, Rig::tailRadius(i + .5));
        }
    }
    groups.push_back({Tail, first, end()});
    auto skull = [&](double ratio) {
        blobs.push_back(
            project(Skull, rig.head, Covariance(rig.headAxes.scaled(Vec {26, 20, 21.5} * ratio))));
    };
    skull(1);
    groups.push_back({Skull, end(), end()});
    for (int side : {1, -1}) {
        Part part = side > 0 ? LeftEar : RightEar;
        first = end() + 1;
        int count = fine ? 12 : 6;
        for (int i = 0; i < count; ++i) {
            double t = double(i) / (count - 1);
            const auto ear = rig.ear(side, 25 * (.4 * t + .6 * t * t));
            blobs.push_back(project(part, ear.center, Covariance(ear.axes.scaled(ear.radii))));
        }
        groups.push_back({part, first, end()});
        skull(.995);
        groups.push_back({part, end() - 1, end()});
    }
}

void Surface::shadow(QPainter &p)
{
    const auto &pose = rig.pose;
    double opacity = clamp(pose[ShadowAlpha]) * .16;
    if (opacity <= .002) return;
    int passes = detailed ? 11 : 8;
    QPointF base(pose[RootX], pose[RootZ]);

    struct Sample {
        QPointF point;
        double extent, limit;
    };

    std::vector<std::array<Sample, 12>> edges(blobs.size());
    for (size_t i = 0; i < blobs.size(); ++i) {
        const auto &b = blobs[i];
        auto center = mix(base, b.shade, pose[ShadowScale]);
        for (int j = 0; j < 12; ++j) {
            auto n = normals[4 * j];
            auto offset = b.shadow.apply(n) * sq(pose[ShadowScale]);
            double radius = std::sqrt(dot(n, offset));
            edges[i][j] = {center + offset / radius, dot(center, n) + radius, -.95 * radius};
        }
    }
    p.save();
    p.scale(1, viewSin);
    auto color = QColor::fromRgbF(0, 0, 0, std::round((1 - std::pow(1 - opacity, 1. / passes)) * 1e5) / 1e5);
    for (int pass = 0; pass < passes; ++pass) {
        double spread = mix(-4.5, 4.5, double(pass) / (passes - 1));
        QPainterPath path;
        path.setFillRule(Qt::WindingFill);
        for (auto g : groups) {
            int skip = g.part >= LeftEar ? g.last - g.first : g.part == Tail ? 2 : 1;
            for (int a = g.first; a < std::max(g.last, g.first + 1); a += skip) {
                int b = std::min(a + skip, g.last);
                auto padding = [&](int i) { return spread * (.55 + std::max(0., blobs[i].height) / 38); };
                double u = padding(a), v = padding(b);
                if (u < -blobs[a].shadeLimit && v < -blobs[b].shadeLimit) continue;
                for (int j = 0; j < 12; ++j) {
                    auto &x = edges[a][j], &y = edges[b][j];
                    double m = std::max(u, x.limit), n = std::max(v, y.limit);
                    auto pt = x.extent + m >= y.extent + n ? x.point + normals[j * 4] * m
                                                           : y.point + normals[j * 4] * n;
                    if (j == 0)
                        path.moveTo(pt);
                    else
                        path.lineTo(pt);
                }
                path.closeSubpath();
            }
        }
        p.fillPath(path, color);
    }
    p.restore();
}

double Surface::depthAt(QPointF point, int exclude) const
{
    double depth = -1e9;
    for (auto &b : blobs) {
        if (exclude & (1 << b.part)) continue;
        QPointF diff = point - b.center;
        if (dot(diff, diff) > b.shape.xx + b.shape.yy) continue;
        double weight = 1 - dot(diff, b.inverse.apply(diff));
        if (weight > 0)
            depth = std::max(depth, b.depth + dot(b.slope, diff) + std::sqrt(weight * b.variance));
    }
    return depth;
}

void Surface::createGrid()
{
    double left = 1e9, top = 1e9, right = -1e9, bottom = -1e9;
    for (auto &b : blobs) {
        double x = std::sqrt(b.shape.xx), y = std::sqrt(b.shape.yy);
        left = std::min(left, b.center.x() - x);
        right = std::max(right, b.center.x() + x);
        top = std::min(top, b.center.y() - y);
        bottom = std::max(bottom, b.center.y() + y);
        for (int i = 0; i < directions; i += stride) {
            auto n = normals[i];
            b.support[i] = dot(n, b.center) + std::sqrt(dot(n, b.shape.apply(n)));
        }
    }
    origin = {std::floor((left - 7) / step) * step, std::floor((top - 7) / step) * step};
    width = int(std::ceil((right + 7 - origin.x()) / step)) + 1;
    height = int(std::ceil((bottom + 7 - origin.y()) / step)) + 1;
    for (auto &part : parts)
        part.assign(width * height, 30);
    merged.resize(width * height);
    scratch.resize(width * height);
    links.resize(width * height * 2);
}

// Sample the signed distance to the convex hull of two neighbouring ellipses.
// Find the best coarse normal, then refine the maximum parabolically.
void Surface::connect(Field &field, int a, int b, double blend, double inset)
{
    std::array<double, directions> support;
    for (int i = 0; i < directions; i += stride)
        support[i] = std::max(blobs[a].support[i], blobs[b].support[i]) - inset;
    const int x0 = std::max(0, int(std::floor((-support[24] - 7 - origin.x()) / step)));
    const int y0 = std::max(0, int(std::floor((-support[36] - 7 - origin.y()) / step)));
    const int x1 = std::min(width - 1, int(std::ceil((support[0] + 7 - origin.x()) / step)));
    const int y1 = std::min(height - 1, int(std::ceil((support[12] + 7 - origin.y()) / step)));
    const auto mid = (blobs[a].center + blobs[b].center) * .5;
    auto extent = [](const Ellipse &e) { return std::sqrt(std::max(e.xx, e.yy) + std::abs(e.xy)); };
    const double radius
        = std::max(extent(blobs[a].shape), extent(blobs[b].shape)) + length(mid - blobs[a].center) - inset;
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            auto &old = field[y * width + x];
            if (old < -7) continue;
            auto point = origin + QPointF(x * step, y * step);
            double limit = std::min(7., old + blend);
            if (radius + limit < 0 || dot(point - mid, point - mid) > sq(radius + limit)) continue;
            auto distance = [&](int i) { return dot(point, normals[i]) - support[i]; };
            int best = 0;
            double peak = distance(0);
            for (int i = 6; i < directions; i += 6) {
                double v = distance(i);
                if (v > peak) {
                    peak = v;
                    best = i;
                }
            }
            if (peak > limit) continue;
            auto advance = [&](int dir) { return (best + dir + directions) % directions; };
            double prev = distance(advance(-stride)), next = distance(advance(stride));
            if (next > peak) {
                do {
                    prev = peak;
                    peak = next;
                    best = advance(stride);
                    next = distance(advance(stride));
                } while (next > peak);
            } else
                while (prev > peak) {
                    next = peak;
                    peak = prev;
                    best = advance(-stride);
                    prev = distance(advance(-stride));
                }
            double curvature = 2 * peak - prev - next;
            if (curvature > 1e-6) peak += sq(next - prev) / (8 * curvature);
            old = smoothMin(old, peak, blend);
        }
}

void Surface::blur(Field &field, int passes)
{
    for (int pass = 0; pass < passes; ++pass) {
        for (int i = 0; i < width * height; i += width) {
            scratch[i] = field[i];
            scratch[i + width - 1] = field[i + width - 1];
            for (int j = i + 1; j < i + width - 1; ++j)
                scratch[j] = (double(field[j - 1]) + 2. * field[j] + field[j + 1]) * .25;
        }
        for (int j = width; j < width * (height - 1); ++j)
            field[j] = (double(scratch[j - width]) + 2. * scratch[j] + scratch[j + width]) * .25;
    }
}

void Surface::build()
{
    if (detailed) assemble(true);
    createGrid();
    for (auto group : groups) {
        int last = std::max(group.first + 1, group.last);
        for (int i = group.first; i < last; ++i) {
            bool ankle = group.part >= ForeLeft && group.part <= HindRight && i == last - 1;
            connect(parts[group.part], i, std::min(i + 1, group.last), ankle ? 2.5 : 0.);
        }
    }
    blendBody();
}

void Surface::blendBody()
{
    auto &body = parts[Torso];
    double floor = rig.pose[RootY];
    double rest
        = (1 - smooth(17, 24, rig.pelvis.y - floor)) * (1 - smooth(.2, .6, std::abs(rig.pose[RootRoll])));
    if (rest > .02) {
        auto lift = [&](int i) { return std::max(0., blobs[i].height - floor - 5); };
        for (int i = 0; i < 4; ++i) {
            int p = paws[i];
            for (int j = i + 1; j < 4; ++j)
                connect(body, p, paws[j], 0, 14 * (1 - rest) + 1.2 * std::max(lift(p), lift(paws[j])));
            if (i < 2 && rig.upright > .05)
                connect(body, chestIndex, p, 0, 14 * (1 - rest * rig.upright) + 1.2 * lift(p));
        }
    }
    auto passes = [&](double r) { return qRound(2 * sq(r) / sq(step)); };
    for (int i = ForeLeft; i <= HindRight; ++i)
        blur(parts[i], passes(1.1));
    for (int i = 0; i < width * height; ++i) {
        double s = smoothMin(body[i], parts[Skull][i], 4);
        for (int j = ForeLeft; j <= HindRight; ++j)
            s = std::min(s, smoothMin(body[i], parts[j][i], .5 + 4.5 * (1 - rest)));
        merged[i]
            = std::min(s, smoothMin(parts[Skull][i], std::min(parts[LeftEar][i], parts[RightEar][i]), 2));
    }
    Field original = merged;
    blur(merged, passes(1.7));
    auto l = rig.ear(1, 0).center.project(), r = rig.ear(-1, 0).center.project();
    for (int i = 0; i < width * height; ++i) {
        QPointF p = origin + QPointF(i % width, i / width) * step;
        double d = std::min(dot(p - l, p - l), dot(p - r, p - r));
        if (d < 144) merged[i] = mix(original[i], merged[i], smooth(4, 12, std::sqrt(d)));
        merged[i] = smoothMin(merged[i], parts[Tail][i], 5);
    }
    blur(merged, 1);
}

// Marching squares. Every grid edge has one ID shared by both adjacent cells.
std::vector<QPolygonF> Surface::contours(const Field &field, double level, int passes)
{
    std::fill(links.begin(), links.end(), -1);
    for (int y = 0; y < height - 1; ++y)
        for (int x = 0; x < width - 1; ++x) {
            int i = y * width + x;
            bool inside[] = {field[i] < level, field[i + 1] < level, field[i + width + 1] < level,
                field[i + width] < level};
            const int edges[] = {2 * i, 2 * i + 3, 2 * (i + width), 2 * i + 1};
            for (int k = 0; k < 4; ++k) {
                if (!inside[k] || inside[(k + 3) % 4]) continue;
                int last = k;
                while (inside[(last + 1) % 4])
                    last = (last + 1) % 4;
                links[edges[(k + 3) % 4]] = edges[last];
            }
        }
    std::vector<QPolygonF> loops;
    for (int start = 0; start < int(links.size()); ++start) {
        if (links[start] < 0) continue;
        QPolygonF loop;
        for (int id = start; id >= 0 && links[id] >= 0;) {
            int i = id / 2;
            bool vertical = id & 1;
            double a = field[i], b = field[i + (vertical ? width : 1)];
            double u = clamp((level - a) / (b - a));
            loop.append(
                origin + QPointF(i % width + (vertical ? 0 : u), i / width + (vertical ? u : 0)) * step);
            id = std::exchange(links[id], -1);
        }
        const int n = loop.size();
        if (n < 6) continue;
        QPolygonF temp(n);
        for (int pass = 0; pass < passes; ++pass) {
            for (int i = 0; i < n; ++i)
                temp[i] = (loop[(i + n - 1) % n] + loop[i] * 2 + loop[(i + 1) % n]) * .25;
            loop.swap(temp);
        }
        loops.push_back(std::move(loop));
    }
    return loops;
}

QPainterPath Surface::shape(double level, int smoothing)
{
    QPainterPath path;
    path.setFillRule(Qt::WindingFill);
    for (auto &line : contours(merged, level, smoothing)) {
        path.moveTo((line.last() + line.first()) * .5);
        for (int i = 0; i < line.size(); ++i)
            path.quadTo(line[i], (line[i] + line[(i + 1) % line.size()]) * .5);
        path.closeSubpath();
    }
    return path;
}

static void filterRim(std::vector<float> &weight, int radius)
{
    int n = weight.size();
    std::vector<float> temp(n);
    for (int op : {1, -1, -1, 1, 0, 0}) {
        for (int i = 0; i < n; ++i) {
            double w = op == 0 ? 0 : weight[i];
            for (int j = -radius; j <= radius; ++j) {
                double v = weight[(i + j + n) % n];
                if (op == 0)
                    w += v;
                else if (op > 0)
                    w = std::max(w, v);
                else
                    w = std::min(w, v);
            }
            temp[i] = op ? w : w / (2 * radius + 1);
        }
        weight.swap(temp);
    }
}

void Surface::rim(QPainterPath &path, const Group &g, const QPolygonF &loop) const
{
    const int n = loop.size();
    int exclude = 1 << g.part;
    bool ear = g.part >= LeftEar, head = g.part == Skull;
    if (head) exclude |= (1 << LeftEar) | (1 << RightEar);
    if (ear) exclude |= 1 << Skull;
    auto tip = ear ? rig.ear(g.part == LeftEar ? 1 : -1, 0).center.project() : QPointF();
    std::vector<float> weights(n);
    std::vector<QPointF> inward(n);
    for (int i = 0; i < n; ++i) {
        auto p = loop[i];
        inward[i] = unit(normal(loop[(i + 2) % n] - loop[(i + n - 2) % n]));
        double depth = 0, weight = 0;
        for (int j = g.first; j <= g.last; ++j) {
            auto &b = blobs[j];
            auto d = p - b.center;
            double gap = length(d) - b.radius;
            if (gap > 12) continue;
            double w = std::exp(-std::max(gap, 0.) / 1.5);
            depth += w * (b.depth + dot(b.slope, d));
            weight += w;
        }
        if (weight < 1e-9) continue;
        double behind = depthAt(p + inward[i] * .6, exclude);
        if (behind < -1e8) continue;
        auto grid = (p - origin) / step;
        int x = std::clamp(qRound(grid.x()), 0, width - 1), y = std::clamp(qRound(grid.y()), 0, height - 1);
        double visible = smooth(ear ? 5 : head ? .8 : .6, ear ? 14 : head ? 5 : 3.6, depth / weight - behind);
        weights[i] = visible * smooth(.8, 2.6, -merged[y * width + x])
            * (ear ? 1 - smooth(7, 15, length(p - tip)) : 1);
    }
    if (*std::max_element(weights.begin(), weights.end()) <= .45) return;
    filterRim(weights, std::max(1, qRound(2.6 / step)));
    int offset = 0;
    while (offset < n && weights[offset] > .04)
        ++offset;
    for (int i = offset; i < n + offset;) {
        if (weights[i % n] <= .04) {
            ++i;
            continue;
        }
        int start = i;
        double distance = 0, peak = 0;
        while (i < n + offset && weights[i % n] > .04) {
            distance += length(loop[(i + 1) % n] - loop[i % n]);
            peak = std::max(peak, double(weights[i % n]));
            ++i;
        }
        if (distance <= 9 || peak <= .45) continue;
        path.moveTo(loop[start % n]);
        for (int k = start + 1; k < i; ++k)
            path.lineTo(loop[k % n]);
        for (int k = i - 1; k >= start; --k) {
            int j = k % n;
            path.lineTo(loop[j] - inward[j] * (weights[j] * std::max(.85, 1 / scale)));
        }
        path.closeSubpath();
    }
}

QPainterPath Surface::rims()
{
    QPainterPath path;
    path.setFillRule(Qt::WindingFill);
    for (auto &g : groups) {
        if (g.part == Torso || (g.part >= LeftEar && g.last - g.first == 1)) continue;
        for (auto &loop : contours(parts[g.part], 0, 3))
            rim(path, g, loop);
    }
    return path;
}
} // namespace Cat
