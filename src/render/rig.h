#pragma once
#include "animation/pose.h"

namespace Cat {
struct Leg {
    Vec hip, knee, paw, foot, direction;
};

struct EarSection {
    Vec center;
    Basis axes;
    Vec radii;
};

struct Rig {
    explicit Rig(const Pose &pose);

    Vec headPoint(Vec p) const { return head + headAxes.apply(p); }

    EarSection ear(int side, double offset) const;

    static double tailRadius(double index) { return mix(4.5, 1.7, std::pow(index / 12, .9)); }

    const Pose &pose;
    Basis orientation, body, headAxes;
    Vec origin, pelvis, chest, head, mid, neckControl, back;
    double upright, spineLength;
    std::array<Leg, 4> limbs;
    std::array<Vec, 13> tail;

private:
    Vec world(Vec p) const { return origin + body.apply(p); }

    void solveLeg(int index, Vec front, Vec across);
    void solveTail(Vec front, Vec base);
};
} // namespace Cat
