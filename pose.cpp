// Cat Cursor by Bitan Paul. Animation channels fitted to piecewise cubic curves.
#include "pose.h"
#include <QDataStream>
#include <QFile>
#include <vector>

namespace Cat {
namespace {
struct ClipInfo {
    const char *name;
    double seconds;
};

constexpr ClipInfo clips[] = {{"idle", 4}, {"walk", .72}, {"run", .44}, {"sit", 4}, {"loading", 3.2},
    {"lieDown", 2.1}, {"sleep", 3.6}, {"wake", 2.8}, {"pawLeft", .42}, {"pawRight", .42}, {"pawBoth", .52},
    {"spinFall", 3.6}, {"purr360", 2.6}, {"stretch", 2.8}, {"meow", 1.1}, {"roll", .64}};
static_assert(std::size(clips) == int(Clip::Roll) + 1);

struct Segment {
    float begin, a, b, c, d;
};

using Curve = std::vector<Segment>;
using Track = std::array<Curve, ChannelCount>;

// Little endian, one segment count per channel, then the normalized cubic coefficients.
// The two extra tracks are the cross-body variants of the single-paw strikes.
const auto &tracks()
{
    static const auto data = [] {
        std::array<Track, std::size(clips) + 2> result;
        QFile file(":/upstream/motion.bin");
        if (!file.open(QIODevice::ReadOnly)) qFatal("Missing animation curves");
        QDataStream stream(&file);
        stream.setByteOrder(QDataStream::LittleEndian);
        stream.setFloatingPointPrecision(QDataStream::SinglePrecision);
        for (auto &track : result)
            for (auto &curve : track) {
                quint32 count;
                stream >> count;
                if (!count || count > file.size() / 20) qFatal("Invalid animation curve");
                curve.resize(count);
            }
        for (auto &track : result)
            for (auto &curve : track)
                for (auto &s : curve)
                    stream >> s.begin >> s.a >> s.b >> s.c >> s.d;
        if (stream.status() != QDataStream::Ok || !stream.atEnd()) qFatal("Invalid animation data");
        return result;
    }();
    return data;
}

Pose evaluate(int index, double t)
{
    const auto &track = tracks()[index];
    Pose pose;
    for (int i = 0; i < ChannelCount; ++i) {
        const auto &curve = track[i];
        auto next = std::upper_bound(curve.begin() + 1, curve.end(), t,
            [](double value, const Segment &s) { return value < s.begin; });
        const auto &s = *(next - 1);
        double end = next == curve.end() ? 1. : next->begin;
        double u = (t - s.begin) / (end - s.begin);
        pose[i] = s.a + u * (s.b + u * (s.c + u * s.d));
    }
    return pose;
}

double pulse(double t, double center, double width)
{
    return .5 + .5 * std::cos(pi * clamp(std::abs(t - center) / width));
}
} // namespace

QString clipName(Clip clip)
{
    return QString::fromLatin1(clips[int(clip)].name);
}

double duration(Clip clip)
{
    return clips[int(clip)].seconds;
}

Pose sample(Clip clip, double t, double yaw)
{
    Pose p = evaluate(int(clip), t);
    if (clip >= Clip::PawLeft && clip <= Clip::PawBoth) {
        double turn;
        if (clip == Clip::PawBoth) {
            turn = -38 * deg * std::sin(yaw) * smooth(.04, .24, t) * (1 - smooth(.28, .4, t));
            p[RootYaw] += turn;
        } else {
            Pose twist = evaluate(int(clip) + 8, t);
            int side = clip == Clip::PawLeft ? 1 : -1;
            double blend = std::max(smooth(-.6, .6, -side * std::sin(yaw)), smooth(-.1, .6, -std::cos(yaw)));
            for (int i = 0; i < ChannelCount; ++i)
                p[i] = mix(p[i], twist[i], blend);
            turn = p[RootYaw];
        }
        // Counter-rotate the supporting feet so they stay planted through the swing.
        auto a = polar(turn);
        for (auto leg : legs) {
            if ((leg == LegFLX && clip != Clip::PawRight) || (leg == LegFRX && clip != Clip::PawLeft))
                continue;
            double x = p[leg], z = p[leg + 2];
            p[leg] = x * a.x() - z * a.y();
            p[leg + 2] = z * a.x() + x * a.y();
        }
        double intensity = t < .4 ? 0 : std::pow(clamp(1 - (t - .4) / .36), 1.4);
        if (clip != Clip::PawRight) p[FxImpactL] = intensity;
        if (clip != Clip::PawLeft) p[FxImpactR] = intensity;
        p[FxPhase] = t < 1 ? clamp((t - .4) / .36) : 0;
    }
    if (clip == Clip::Loading) p[SpinnerPhase] = fract(.75 + 4 * t);
    if (clip == Clip::Sleep) p[FxPhase] = t;
    if (clip == Clip::SpinFall) {
        p[EyesPhase] = t < .92 ? 3 * t * tau : 0;
        p[FxPhase] = t < .95 ? fract(t * 3) : 0;
    }
    if (clip == Clip::Purr) p[FxPhase] = fract(t * 2);
    if (clip == Clip::Meow) p[FxBoil] = int(t * 1.1 * 7) % 3;
    return p;
}

Pose stretch(double t, double height)
{
    Pose p = sample(Clip::Stretch, t);
    double lift = clamp(height / 34);
    p[PelvisY] -= 2 * lift;
    p[ChestY] += 8 * lift;
    p[HeadY] += 27 * lift;
    p[HeadZ] -= 9 * lift;
    p[HeadPitch] -= 2 * lift * deg;
    p[LegFLX] -= lift;
    p[LegFRX] += lift;
    p[LegFLY] = p[LegFRY] = height;
    return p;
}

void applyMeow(Pose &p, double amount, double time, double loud)
{
    const double a = amount * (.6 + .4 * loud), open = clamp(amount), shake = std::max(0., amount) * loud;
    p[PelvisY] -= 1.5 * a;
    p[ChestY] += 3 * a;
    p[ChestZ] += 1.5 * a;
    p[HeadY] += 6 * a;
    p[HeadZ] += 3 * a;
    p[HeadPitch] -= 19 * deg * a;
    for (auto ear : {EarLPitch, EarRPitch}) {
        p[ear] += 20 * deg * a;
        p[ear + 1] += 16 * deg * a;
    }
    p[TailLift] += 16 * deg * a;
    p[TailCurlUp] -= 22 * deg * a;
    p[MouthOpen] = std::max(p[MouthOpen], open * (.62 + .38 * loud) * (1 + .07 * std::sin(time * 41)));
    p[HeadX] += .5 * shake * std::sin(time * 67);
    p[HeadRoll] += 1.6 * deg * shake * std::sin(time * 53);
    p[EyesHappy] = std::max(p[EyesHappy], smooth(.3, .7, amount));
    p[FxMeow] = std::max(p[FxMeow], open);
    p[FxLoud] = loud;
    p[FxBoil] = int(time * 7) % 3;
}

double meowEnvelope(double t)
{
    return smooth(.03, .17, t) * (1 - smooth(.72, .95, t)) - .16 * pulse(t, .03, .05);
}
} // namespace Cat
