#pragma once
#include "gesture.h"
#include "pose.h"
#include <QSizeF>
#include <functional>
#include <limits>
#include <optional>

namespace Cat {
struct Frame {
    Pose pose {};
    QPointF origin, hotspot, grip;
    double gripWeight = 0, away = 0, heading = 0;
    Clip state = Clip::Idle;
};

class Controller
{
public:
    Controller(QPointF pointer, QSizeF size, double scale);
    void configure(QSizeF size, double scale);
    void move(QPointF point, double ms);
    void press(Clip paw, QPointF point, double ms);
    void scroll(double delta, double ms);
    void meow(double loud);
    bool grab(double height, double offset, double until = std::numeric_limits<double>::infinity());

    void drop()
    {
        if (hold) hold->on = false;
    }

    void leave()
    {
        strokes = {};
        gesture = {};
        seen = false;
    }

    void endLoading() { loadingUntil = 0; }

    void trigger(Clip clip);
    Frame update(double dt, double ms);
    std::function<void(double)> voice;
    std::function<void(Clip, QPointF)> hit;
    std::function<void(Clip, Clip)> changed;

private:
    // Ground coordinates are (x,z). Only the input and final frame are screen pixels.
    QPointF ground(QPointF p) const { return {p.x() / scale, p.y() / (scale * viewSin)}; }

    QPointF screen(QPointF p) const { return {p.x() * scale, p.y() * scale * viewSin}; }

    QPointF bounded(QPointF p) const;
    QPointF pointerSpeed() const;
    void change(Clip clip, double seconds, double phase = 0);
    void idle(double seconds);
    void rest(Clip clip);
    void wake(bool fast);
    void runToPointer();
    void queuePaw(Clip clip);
    void resetTimer(double threshold = 0);
    double restingYaw() const;
    void steer(double dt, QPointF goal, QPointF speed);
    QPointF follow(double dt, QPointF aim, QPointF speed, bool moved, bool loading);
    void advance(double dt, double offset, double speed, bool moved);
    double walk(double dt);
    double matchFeet(Clip clip) const;
    void applyPaw(Pose &p, double dt);
    void overlay(Pose &p, double dt, QPointF aim);
    void blend(Pose &p, double dt);
    void dynamics(Pose &p, double dt, QPointF aim, QPointF speed);
    void feet(Pose &p, double dt, double lift);
    Clip visibleClip(bool loading) const;
    bool reaching(int leg) const;

    struct Point {
        QPointF pos;
        double time;
    };

    QSizeF size;
    double scale, now = 0, lastMove = -1;
    QPointF pointer, restPoint, root, target, velocity;
    bool seen = false;
    std::deque<Point> history;
    Strokes strokes;
    Gesture gesture;
    double focus = 0, lastStroke = -1e9, cooldown = -1e9, nextPurr = -1e9;
    bool armed = true, played = false;
    QPointF focusCenter;
    std::optional<Clip> pendingGesture, pendingRest;

    struct Dash {
        double speed, maximum;
    };

    struct Turn {
        double angle, rate;
    };

    struct Circle {
        double t, duration, radius, side, yaw;
        QPointF center, pointer;
    };

    std::optional<Dash> dash;
    std::optional<Turn> turn;
    std::optional<Circle> circle;
    double yaw = -pi / 4, angular = 0, turnSide = 0, desired = -pi / 4, reverseDistance = 0, sidestep = 0;
    bool reversing = false;
    double walkStretch = 1, speed = 0, phase = 0, idlePhase = 0, slowTime = 0, fastTime = 0, slip = 0,
           wakeJump = 0, air = 0;
    double quiet = 0, threshold = 0, loadingUntil = 0, spin = 0, loadingAlpha = 0;
    Clip gait = Clip::Idle, visible = Clip::Idle;

    struct Action {
        Clip clip = Clip::Idle;
        double t = 0;
        bool full = false;
        QPointF center;
        double span = 0, far = 0, rate = 0, progress = 0;
    } action;

    struct Strike {
        Clip clip;
        double t = 0;
        bool reached = false, impact = false, chained = false;
        double moving = -1;
        QPointF point;

        explicit Strike(Clip clip)
            : clip(clip)
        {
        }
    };

    struct Meow {
        double t, clock, loud, target;
    };

    struct Hold {
        bool on = true;
        double weight = 0, height = 0, offset = 0, shift = 0, t = 0, until = 0;
        QPointF point;
    };

    std::optional<Strike> paw;
    std::deque<Clip> queue, waiting;
    std::optional<Meow> call;
    std::optional<Hold> hold;

    struct Wheel {
        double delta = 0, side = 1, rate = 0, until = -1e9, demo = -1e9;
    } wheel;

    struct Blend {
        double duration = 0, t = 0;
        Pose offset {}, velocity {};
    } transition;

    Pose current, previous;
    double lastDt = 1. / 60, fxPhase = 0, eyePhase = 0;
    QPointF filtered, lag, accel, gaze;
    double tail = 0, tailSpeed = 0, look = 0, weight = 1;

    struct Step {
        double t, duration, height;
        QPointF start, goal;
    };

    struct Foot {
        QPointF point, base, offset;
        double y = 0, height = 0, curl = 0;
        std::optional<Step> step;
        bool down = true;
    };

    std::array<Foot, 4> planted;
    bool initialized = false;
};
} // namespace Cat
