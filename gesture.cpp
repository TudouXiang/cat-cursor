#include "gesture.h"

namespace Cat {
// A reversal completes a stroke. Ignore very small movements around a turning point.
bool Strokes::add(QPointF point, double ms)
{
    if (since < 0) {
        last = start = extreme = point;
        since = until = ms;
        return false;
    }
    double step = length(point - last);
    QPointF axis = extreme - start;
    double span = length(axis);
    if (step < 2.5) {
        if (span < 4) since = ms;
        return false;
    }
    last = point;
    distance += step;
    double delta = dot(point - extreme, axis);
    if (span < 4 || delta >= 0) {
        extreme = point;
        until = ms;
        path = distance;
        return false;
    }
    if (-delta / span < std::max(5., .1 * span)) return false;
    strokes.push_front({axis / span, (start + extreme) * .5, span, std::max(.004, (until - since) / 1000),
        path, since, until});
    if (strokes.size() > 24) strokes.pop_back();
    start = extreme;
    since = until;
    extreme = point;
    until = ms;
    path = distance = length(point - start);
    return true;
}

Gesture Strokes::read(double ms) const
{
    Gesture g;
    if (strokes.empty() || ms - strokes.front().end >= 420) return g;
    for (auto &s : strokes) {
        if (s.length < 7 || s.duration > .6
            || s.path / s.length > 1.27 + (s.length < 32 ? 4.5 : 1.5) / s.length)
            break;
        if (g.count) {
            auto &last = strokes[g.count - 1];
            if (dot(s.axis, last.axis) > -.78 || last.start - s.end > 60) break;
        }
        ++g.count;
    }
    int n = std::min(2, g.count);
    for (int i = 0; i < n; ++i) {
        g.center += strokes[i].center / n;
        g.span = std::max(g.span, strokes[i].length);
    }

    struct Stats {
        double total = 0, duration = 0, shortest = 1e9, longest = 0, slowest = 1e9;

        double speed() const { return total / duration; }
    };

    auto stats = [&](int begin, int end) {
        Stats result;
        for (int i = begin; i < end; ++i) {
            auto &s = strokes[i];
            result.total += s.length;
            result.duration += s.duration;
            result.shortest = std::min(result.shortest, s.length);
            result.longest = std::max(result.longest, s.length);
            result.slowest = std::min(result.slowest, s.length / s.duration);
        }
        return result;
    };
    if (g.count >= 4) {
        auto hard = stats(0, 4);
        if (hard.duration <= 1 && hard.total >= 220 && hard.speed() >= 1100 && hard.slowest >= 420
            && hard.shortest >= .25 * hard.longest) {
            g.kind = Gesture::Hard;
            return g;
        }
    }
    int soft = 0;
    for (int i = 0; i < g.count; ++i) {
        const auto &s = strokes[i];
        if (ms - s.start < 2600 && s.length <= 200 && s.duration >= .06) {
            if (i != soft) return g;
            ++soft;
        }
    }
    if (soft < 3) return g;
    auto all = stats(0, soft), first = stats(0, 3);
    double recent = stats(0, 2).speed(), span = length(extreme - start);
    bool growing = recent > 1.5 * stats(2, soft).speed()
        || (span > .6 * strokes[0].length
            && span / std::max(.03, (until - since) / 1000) > 1.875 * all.speed());
    if (!growing && ms - strokes[soft - 1].start >= 450 && all.duration / soft <= .36 && all.speed() >= 40
        && all.speed() < 1100 && recent < 1100 && first.shortest >= .3 * first.longest
        && length(strokes[0].center - strokes[2].center) < 1.1 * all.total / soft)
        g.kind = Gesture::Soft;
    return g;
}
} // namespace Cat
