#pragma once
#include "geometry.h"
#include <QString>

namespace Cat {
// Stored in this order in the animation resource.
enum Channel {
    RootX,
    RootY,
    RootZ,
    RootYaw,
    RootPitch,
    RootRoll,
    RootPivotY,
    RootSquash,
    PelvisX,
    PelvisY,
    PelvisZ,
    PelvisRoll,
    ChestX,
    ChestY,
    ChestZ,
    ChestRoll,
    HeadX,
    HeadY,
    HeadZ,
    HeadYaw,
    HeadPitch,
    HeadRoll,
    EarLPitch,
    EarLSplay,
    EarRPitch,
    EarRSplay,
    LegFLX,
    LegFLY,
    LegFLZ,
    LegFLCurl,
    LegFRX,
    LegFRY,
    LegFRZ,
    LegFRCurl,
    LegBLX,
    LegBLY,
    LegBLZ,
    LegBLCurl,
    LegBRX,
    LegBRY,
    LegBRZ,
    LegBRCurl,
    TailLift,
    TailSide,
    TailCurlUp,
    TailCurlSide,
    TailWave,
    TailPhase,
    TailGround,
    EyesOpen,
    EyesLookX,
    EyesLookY,
    EyesHappy,
    EyesDizzy,
    EyesPhase,
    MouthOpen,
    SpinnerAlpha,
    SpinnerPhase,
    ShadowAlpha,
    ShadowScale,
    FxZzz,
    FxHearts,
    FxStars,
    FxImpactL,
    FxImpactR,
    FxPurr,
    FxMeow,
    FxLoud,
    FxBoil,
    FxPhase,
    ChannelCount
};

using Pose = std::array<double, ChannelCount>;
constexpr std::array<int, 4> legs {LegFLX, LegFRX, LegBLX, LegBRX};

inline Vec position(const Pose &p, int first)
{
    return {p[first], p[first + 1], p[first + 2]};
}

enum class Clip {
    Idle,
    Walk,
    Run,
    Sit,
    Loading,
    LieDown,
    Sleep,
    Wake,
    PawLeft,
    PawRight,
    PawBoth,
    SpinFall,
    Purr,
    Stretch,
    Meow,
    Roll
};
QString clipName(Clip clip);
double duration(Clip clip);
Pose sample(Clip clip, double phase, double yaw = 0);
Pose stretch(double phase, double height);
double meowEnvelope(double t);
void applyMeow(Pose &pose, double amount, double time, double loud);
} // namespace Cat
