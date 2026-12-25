#pragma once
#include "rig.h"
#include <QPainter>
#include <QPainterPath>
#include <vector>

namespace Cat {
enum Part { Torso, ForeLeft, ForeRight, HindLeft, HindRight, Tail, Skull, LeftEar, RightEar, PartCount };

struct Sweep {
    Vec a, b, c;
    double start, middle, end;

    Vec at(double t) const { return quad(a, b, c, t); }

    Vec tangent(double t) const
    {
        return (at(std::min(1., t + .05)) - at(std::max(t - .05, 0.))).normalized();
    }

    double radius(double t) const { return quad(start, middle, end, t); }
};

struct Ellipse {
    double xx, xy, yy;

    QPointF apply(QPointF v) const { return {xx * v.x() + xy * v.y(), xy * v.x() + yy * v.y()}; }
};

struct Blob {
    Part part;
    QPointF center, slope, shade;
    Ellipse shape, inverse, shadow;
    double depth, variance, height, shadeLimit, radius;
    std::array<double, 48> support;
};

struct Group {
    Part part;
    int first, last;
};

class Surface
{
public:
    Surface(const Rig &rig, double scale);
    void shadow(QPainter &painter);
    void build();
    double depthAt(QPointF point, int exclude = 0) const;
    QPainterPath shape(double level, int smoothing);
    QPainterPath rims();
    const Rig &rig;
    const bool detailed;
    Sweep spine;
    std::array<Sweep, 4> legs;

private:
    using Field = std::vector<float>;
    const double scale, step;
    const int stride;
    std::vector<Blob> blobs;
    std::vector<Group> groups;
    int chestIndex = 0;
    std::array<int, 4> paws;
    int width = 0, height = 0;
    QPointF origin;
    std::array<Field, PartCount> parts;
    Field merged, scratch;
    std::vector<int> links;
    void assemble(bool fine);
    void createGrid();
    void connect(Field &field, int a, int b, double blend = 0, double inset = 0);
    void blendBody();
    void blur(Field &field, int passes);
    std::vector<QPolygonF> contours(const Field &field, double level, int passes);
    void rim(QPainterPath &path, const Group &group, const QPolygonF &loop) const;
};
} // namespace Cat
