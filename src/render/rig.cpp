// Port of the Cat Cursor rig by Bitan Paul · https://cat-cursor-xi.vercel.app/
#include "rig.h"

namespace Cat {
Rig::Rig(const Pose &p)
    : pose(p)
{
    orientation = Basis::rotation(p[RootYaw], p[RootPitch], p[RootRoll]);
    const double squash = clamp(p[RootSquash], .4, 2), width = 1 / std::sqrt(squash);
    body = orientation.scaled({width, squash, width});
    origin = position(p, RootX) + (up - orientation.y) * p[RootPivotY];
    Vec hips = position(p, PelvisX), shoulders = position(p, ChestX);
    Vec span = shoulders - hips, spine = span.normalized();
    spineLength = span.norm();
    upright = smooth(.05, .85, spine.y);
    Vec front = Vec {span.x, 0, std::max(span.z, -6.) + 9 + 6 * upright}.normalized();
    back = mix(up, front * (-1), upright).reject(spine).normalized(up);
    origin.y += std::max(0., 8 + p[RootY] - std::min(world(hips).y, world(shoulders).y));
    pelvis = world(hips);
    chest = world(shoulders);
    mid = world(mix(hips, shoulders, .5) + back * clamp(1.5 + (28 - spineLength) * .35, -2, 7));
    neckControl = world(shoulders + spine * 6);
    headAxes = body.compose(Basis::rotation(p[HeadYaw], p[HeadPitch], p[HeadRoll])).scaled({.8, .8, .8});
    head = world(mix(shoulders, position(p, HeadX), .85));
    const double radius = std::hypot(26 * headAxes.x.y, 20 * headAxes.y.y, 21.5 * headAxes.z.y);
    head.y = std::max(head.y, p[RootY] + radius);
    for (int i = 0; i < 4; ++i)
        solveLeg(i, front, up.cross(front));
    solveTail(front, hips - spine * (9 + upright) - front * (3 + 7 * upright) + back * (3 * (1 - upright)));
}

struct JointPair {
    Vec knee, paw;
};

static JointPair bend(Vec hip, Vec paw, Vec pole, bool fore)
{
    double upper = fore ? 10.5 : 11.5, lower = fore ? 10.5 : 11;
    const double reach = (upper + lower) * .985;
    auto axis = (paw - hip).normalized(down);
    double d = (paw - hip).norm();
    double extension = clamp(d / reach, 1, 1.7);
    upper *= extension;
    lower *= extension;
    if (d > reach * 1.7) {
        d = reach * 1.7;
        paw = hip + axis * d;
    }
    d = std::max(d, std::abs(upper - lower) + .5);
    Vec hint = pole.reject(axis);
    if (hint.norm() < .05) hint = up.reject(axis);
    double along = clamp((sq(upper) - sq(lower) + sq(d)) / (2 * d), -upper, upper);
    auto knee = hip + axis * along + hint.normalized(up) * std::sqrt(std::max(0., sq(upper) - sq(along)));
    return {knee, paw};
}

void Rig::solveLeg(int i, Vec front, Vec across)
{
    const bool fore = i < 2;
    const int side = i % 2 ? -1 : 1;
    const double roll = pose[fore ? ChestRoll : PelvisRoll];
    const double lateral = side * (fore ? 8.6 : 9.2 + 2 * upright);
    const double drop = fore ? 5 + upright : 5 - 4 * upright;
    Vec hip = position(pose, fore ? ChestX : PelvisX)
        + across * (lateral * std::cos(roll) + drop * std::sin(roll))
        + up * (lateral * std::sin(roll) - drop * std::cos(roll))
        + front * (fore ? 1 + 9.5 * upright : 2.5 * upright);
    Vec target = position(pose, legs[i]);
    Vec ankle = target + up * 4.6, axis = (ankle - hip).normalized(down);
    double sign = fore ? -1 : 1;
    Vec pole = axis.cross(across) * sign + (fore ? up : front) * (.7 * sign * sq(axis.dot(across)))
        + across * (.28 * side);
    auto [knee, paw] = bend(hip, ankle, pole, fore);
    Vec natural = (Vec {.1 * side, 0, 1} + front * .6).normalized();
    Vec lifted = ((paw - knee).normalized(down) + front * (fore ? .9 : 0)).normalized();
    Vec dir = mix(natural, lifted, smooth(4, 16, target.y) * .85).normalized(natural);
    dir = mix(dir, Vec {0, -1, -.25}, clamp(pose[legs[i] + 3]) * .8).normalized(natural);
    limbs[i] = {world(hip), world(knee), world(paw), world(paw + dir * 1.8 - up * .2), dir};
}

void Rig::solveTail(Vec front, Vec base)
{
    constexpr double segment = 52. / 12;
    auto lift = polar(pose[TailLift]);
    Basis turn = orientation.compose(Basis::rotation(-pose[TailSide]));
    Vec tangent = turn.apply(up * lift.y() - front * lift.x());
    Vec vertical = turn.apply(up * lift.x() + front * lift.y());
    Vec groundDir = turn.apply(front * (-1)).horizontal();
    groundDir = groundDir.norm() > .05 ? groundDir.normalized() : forward;
    const double floor = pose[RootY], contact = clamp(pose[TailGround]), curl = pose[TailCurlUp] / 12;
    tail[0] = world(base);
    tail[0].y += contact * std::max(0., floor + tailRadius(0) - tail[0].y);
    double previousWave = 0;
    for (int i = 1; i <= 12; ++i) {
        double t = i / 12.;
        double wave = pose[TailWave] * std::sin(pose[TailPhase] - 3.6 * t) * (.15 + .85 * t);
        double side = clamp(pose[TailCurlSide] / 12 + wave - previousWave, -1.2, 1.2);
        previousWave = wave;
        Vec dir = (tangent - vertical.cross(tangent) * std::tan(side)).normalized();
        tangent = (dir * std::cos(curl) + vertical * std::sin(curl)).normalized();
        vertical = (vertical - dir * (std::sin(curl) / std::max(.2, std::cos(curl))))
                       .normalized()
                       .reject(tangent)
                       .normalized();
        Vec prev = tail[i - 1], next = prev + tangent * segment;
        double minY = floor + tailRadius(i);
        if (contact > 0 && next.y < minY) {
            const double push = std::min(1., (minY - next.y) / segment);
            const double y = mix(next.y, minY, contact);
            const double reach
                = std::sqrt(std::max(.05, sq(segment) - sq(clamp(y - prev.y, -segment, segment))));
            Vec slide = (tangent.horizontal() + groundDir * std::max(0., .45 - tangent.dot(groundDir)))
                            .normalized();
            Vec corrected = prev.horizontal() + slide * reach + up * y;
            Vec normal = (vertical + up * (3 * push * contact))
                             .reject((corrected - prev).normalized())
                             .normalized(up);
            next = mix(next, corrected, contact);
            tangent = (next - prev).normalized();
            vertical = mix(vertical, normal, contact).reject(tangent).normalized(vertical);
        }
        groundDir = (groundDir * (1 - tangent.horizontal().norm()) + tangent.horizontal()).normalized();
        tail[i] = next;
    }
}

EarSection Rig::ear(int side, double offset) const
{
    auto taper
        = [&](double power) { return std::pow(1 - std::pow(1 - std::min(offset / 34, 1.), power), .86); };
    double outer = 1 + 10.4 * taper(1.9), inner = 1 + 12.5 * taper(1.6);
    double weight = smooth(-34, -10, -offset);
    int key = side == 1 ? EarLPitch : EarRPitch;
    const double pitch = -pose[key] * weight, roll = -pose[key + 1] * weight;
    Basis swivel = Basis::rotation(0, 0, side * roll).compose(Basis::rotation(0, pitch));
    Vec pivot {15. * side, 13, -2};
    Vec point {side * (15.5 + (outer - inner) * .5), 41 - offset, -2.5 + .06 * offset};
    return {headPoint(pivot + swivel.apply(point - pivot)), headAxes.compose(swivel),
        {(outer + inner) * .5, 1 + .03 * offset, 1 + 9.5 * taper(1.5)}};
}
} // namespace Cat
