// Native desktop adaptation of Bitan Paul's Cat Cursor controller.
#include "controller.h"

namespace Cat {
namespace {
constexpr double reach = 41.8; // Front paw reach plus the toe offset.
constexpr double hitPhase = .4;
const double depthScale = std::pow(viewSin, .62);

double projectedLength(QPointF v)
{
    return std::hypot(v.x(), v.y() * depthScale);
}

double angle(QPointF v)
{
    return std::atan2(v.x(), v.y());
}

double sign(double v)
{
    return (v > 0) - (v < 0);
}

double ease(double dt, double lag)
{
    return 1 - std::exp(-dt / lag);
}

QPointF limit(QPointF v, double distance)
{
    double d = length(v);
    return d > distance ? v * (distance / d) : v;
}

bool resting(Clip c)
{
    return c == Clip::Sit || c == Clip::LieDown || c == Clip::Sleep;
}

bool spinning(Clip c)
{
    return c == Clip::SpinFall || c == Clip::Purr;
}

struct Gait {
    double stride;
    std::array<double, 4> middle;
    std::array<double, 72> air;

    explicit Gait(Clip c)
        : stride(c == Clip::Walk ? 40 : 100)
    {
        std::array<double, 4> lo, hi;
        lo.fill(1e9);
        hi.fill(-1e9);
        std::array<bool, 72> flying;
        for (int i = 0; i < 72; ++i) {
            auto p = sample(c, i / 72.);
            flying[i] = true;
            for (int j = 0; j < 4; ++j) {
                int k = legs[j];
                lo[j] = std::min(lo[j], p[k + 2]);
                hi[j] = std::max(hi[j], p[k + 2]);
                if (p[k + 1] <= .4) flying[i] = false;
            }
        }
        for (int j = 0; j < 4; ++j)
            middle[j] = (lo[j] + hi[j]) * .5;
        for (int i = 0; i < 72; ++i) {
            if (!flying[i]) {
                air[i] = -1;
                continue;
            }
            int a = 0, b = 0;
            while (a < 72 && flying[(i - a - 1 + 72) % 72])
                ++a;
            while (b < 72 && flying[(i + b + 1) % 72])
                ++b;
            air[i] = (a + .5) / (a + b + 1);
        }
    }
};

const Gait &cycle(Clip clip)
{
    static const Gait walking(Clip::Walk), running(Clip::Run);
    return clip == Clip::Walk ? walking : running;
}

double sittingPhase()
{
    static const double phase = [] {
        double best = 1e9, phase = 0;
        Pose sit = sample(Clip::Sit, 0);
        for (int i = 0; i <= 80; ++i) {
            double t = .6 * i / 80;
            Pose p = sample(Clip::LieDown, t);
            double error = 0;
            for (int j : {PelvisX, ChestX, HeadX})
                for (int k = 0; k < 3; ++k)
                    error += sq(p[j + k] - sit[j + k]);
            if (error < best) {
                best = error;
                phase = t;
            }
        }
        return phase;
    }();
    return phase;
}

double risingPhase()
{
    static const double phase = [] {
        double height = sample(Clip::Idle, 0)[PelvisY] * .8;
        for (int i = 0; i <= 100; ++i)
            if (sample(Clip::Wake, i / 100.)[PelvisY] > height) return i / 100.;
        return .35;
    }();
    return phase;
}
} // namespace

Controller::Controller(QPointF point, QSizeF size, double scale)
    : size(size)
    , scale(scale)
    , pointer(point)
    , restPoint(point)
    , root(ground(point) - heading(-pi / 4) * reach)
    , target(ground(point))
    , current(sample(Clip::Idle, 0))
    , previous(current)
{
}

QPointF Controller::bounded(QPointF p) const
{
    return {clamp(p.x(), 0, size.width()), clamp(p.y(), 0, size.height())};
}

void Controller::configure(QSizeF bounds, double zoom)
{
    size = bounds;
    if (bounded(pointer) != pointer) {
        pointer = bounded(pointer);
        history.clear();
        strokes = {};
        runToPointer();
    }
    if (scale == zoom) return;
    QPointF old = ground(pointer);
    scale = zoom;
    QPointF d = ground(pointer) - old;
    root += d;
    target += d;
    focusCenter += d;
    action.center += d;
    if (hold) hold->point += d;
    if (circle) circle->center += d;
    if (paw) paw->point += d;
    for (auto &f : planted) {
        f.point += d;
        if (f.step) {
            f.step->start += d;
            f.step->goal += d;
        }
    }
}

void Controller::change(Clip clip, double seconds, double t)
{
    if (spinning(action.clip) || action.clip == Clip::LieDown) {
        yaw = wrap(yaw + current[RootYaw]);
        desired = wrap(desired + current[RootYaw]);
        previous[RootYaw] -= current[RootYaw];
        current[RootYaw] = 0;
        angular = 0;
    }
    action = {};
    action.clip = clip;
    action.t = t;
    transition = {seconds};
}

void Controller::idle(double seconds)
{
    change(Clip::Idle, seconds);
    gait = Clip::Idle;
    idlePhase = 0;
}

void Controller::resetTimer(double margin)
{
    quiet = 0;
    restPoint = pointer;
    threshold = margin;
}

void Controller::runToPointer()
{
    dash = Dash {0, clamp((length(ground(pointer) - root) - reach) / .3, 500, 9000)};
}

void Controller::move(QPointF point, double ms)
{
    point = bounded(point);
    bool jump = length(point - pointer) > 150 && (lastMove < 0 || ms - lastMove > 70 || !seen);
    pointer = point;
    lastMove = std::max(lastMove, ms);
    seen = true;
    if (jump) {
        runToPointer();
        strokes = {};
        history.clear();
    }
    history.push_back({point, lastMove});
    if (history.size() > 400) history.erase(history.begin(), history.begin() + 200);
    if (circle && length(point - circle->pointer) > 18) circle.reset();
    if (jump || circle || !strokes.add(point, lastMove)) return;
    gesture = strokes.read(lastMove);
    if (gesture.count >= 2) lastStroke = lastMove;
    if (!gesture.kind || action.clip == Clip::SpinFall || hold || !armed || lastMove < cooldown) return;
    if (gesture.kind == Gesture::Soft && (played || lastMove < nextPurr || action.clip == Clip::Purr)) return;
    pendingGesture = gesture.kind == Gesture::Hard ? Clip::SpinFall : Clip::Purr;
    armed = false;
}

void Controller::scroll(double delta, double ms)
{
    wheel.delta += clamp(delta, -600, 600);
    wheel.side = sign(delta);
    wheel.until = std::max(wheel.until, std::min(ms, now + 100) + 160);
}

void Controller::wake(bool fast)
{
    Clip c = action.clip;
    if (c == Clip::Sit || c == Clip::Loading || c == Clip::Roll
        || (c == Clip::LieDown && action.t < sittingPhase() + .12))
        idle(.17);
    else if (c == Clip::Purr)
        idle(.14);
    else if (c == Clip::LieDown || c == Clip::Sleep) {
        change(Clip::Wake, c == Clip::Sleep ? .05 : .12);
        action.full = !fast;
        if (fast) wakeJump = 1;
    } else if (c == Clip::Wake && fast && action.full) {
        if (action.t > risingPhase())
            idle(.16);
        else
            action.full = false;
    }
}

void Controller::press(Clip clip, QPointF point, double ms)
{
    move(point, ms);
    circle.reset();
    pendingRest.reset();
    resetTimer();
    if (action.clip == Clip::SpinFall || (hold && hold->on)) return;
    if (!waiting.empty() || dash) {
        if (waiting.empty()) wake(true);
        waiting.push_back(clip);
        if (waiting.size() > 3) waiting.pop_front();
    } else
        queuePaw(clip);
}

void Controller::queuePaw(Clip clip)
{
    if (action.clip == Clip::Purr) change(Clip::Idle, .12);
    if (resting(action.clip) || action.clip == Clip::Wake || action.clip == Clip::Loading
        || action.clip == Clip::Roll)
        idle(.13);
    if (!paw) {
        paw.emplace(clip);
        queue.clear();
    } else if (queue.size() < 3)
        queue.push_back(clip);
    else
        queue.back() = clip;
}

void Controller::meow(double loud)
{
    if (action.clip == Clip::SpinFall) return;
    resetTimer();
    if (voice) voice(loud);
    if (action.clip == Clip::LieDown || action.clip == Clip::Sleep || action.clip == Clip::Wake) idle(.16);
    if (!call) {
        call = Meow {0, 0, loud, loud};
        return;
    }
    call->target = loud;
    // Repeated calls re-enter the opening curve at the same mouth height.
    if (call->t > .72) {
        double level = meowEnvelope(call->t), a = .05, b = .17;
        for (int i = 0; i < 12; ++i) {
            double m = (a + b) / 2;
            (meowEnvelope(m) < level ? a : b) = m;
        }
        call->t = a;
    } else
        call->t = std::min(.17, call->t);
}

bool Controller::grab(double height, double offset, double until)
{
    if (action.clip == Clip::SpinFall) return false;
    circle.reset();
    turn.reset();
    pendingRest.reset();
    waiting.clear();
    paw.reset();
    queue.clear();
    threshold = 0;
    if (action.clip != Clip::Idle) idle(.16);
    if (!hold) hold.emplace();
    hold->on = true;
    hold->height = height;
    hold->offset = offset;
    hold->until = until;
    hold->point = {};
    return true;
}

void Controller::trigger(Clip c)
{
    if (hold && std::isfinite(hold->until)) drop();
    circle.reset();
    dash.reset();
    turn.reset();
    pendingRest.reset();
    if (c >= Clip::PawLeft && c <= Clip::PawBoth) {
        if (action.clip != Clip::SpinFall) {
            queuePaw(c);
            quiet = 0;
        }
        return;
    }
    paw.reset();
    queue.clear();
    waiting.clear();
    if (c == Clip::Meow) {
        meow(1);
        return;
    }
    resetTimer(24);
    if (spinning(c)) {
        pendingGesture = c;
        armed = false;
    } else if (c == Clip::Stretch)
        grab(0, 0, now + 2400);
    else if (c == Clip::Roll) {
        wheel.side = 1;
        wheel.rate = 1800;
        wheel.until = wheel.demo = now + 1600;
    } else if (c == Clip::Loading)
        loadingUntil = now + 4000;
    else if (c == Clip::Walk || c == Clip::Run) {
        bool run = c == Clip::Run;
        double radius = run ? 135 : 46;
        double side
            = dot(ground({size.width() / 2, size.height() / 2}) - root, normal(heading(yaw))) >= 0 ? 1 : -1;
        wake(true);
        if (action.clip != Clip::SpinFall)
            circle
                = Circle {0, tau * radius / (run ? 340 : 105), radius, side, yaw, ground(pointer), pointer};
    } else if (resting(c)) {
        if (std::abs(wrap(restingYaw() - yaw)) > .05 || action.clip == Clip::SpinFall) {
            if (action.clip != Clip::Idle) idle(.16);
            gait = Clip::Idle;
            pendingRest = c;
        } else
            rest(c);
    } else if (c == Clip::Idle)
        idle(.16);
    else {
        change(c, .32);
        action.full = true;
    }
}

void Controller::rest(Clip c)
{
    pendingRest.reset();
    quiet = c == Clip::Sleep ? 2.2 : 1;
    change(c, c == Clip::LieDown ? .16 : .32);
}

QPointF Controller::pointerSpeed() const
{
    if (history.size() < 2) return {};
    double start = std::max(now, history.back().time) - 50;
    int i = int(history.size()) - 1;
    while (i > 0 && history[i].time > start)
        --i;
    const Point &first = history[i];
    QPointF pos = first.pos;
    if (first.time < start && i + 1 < int(history.size())) {
        auto &next = history[i + 1];
        double span = next.time - first.time;
        pos = span > 120 ? next.pos : mix(pos, next.pos, clamp((start - first.time) / std::max(1., span)));
    }
    return (history.back().pos - pos) / .05;
}

double Controller::restingYaw() const
{
    auto penalty = [&](double a) {
        QPointF pos = screen(ground(pointer) - heading(a) * reach);
        return .06 * std::max({0., 20 - pos.x() / scale, (pos.x() - size.width()) / scale + 20})
            + (pos.y() > 60 * scale && pos.y() < size.height() ? 0 : 50);
    };
    double current = wrap(yaw);
    if (current > -1.35 && current < -.5 && !penalty(current)) return current;
    double best = 1e9, result = current;
    for (int i = -20; i <= 20; ++i) {
        double a = i * pi / 20,
               cost = std::abs(wrap(a - current)) + 3 * std::abs(wrap(a - clamp(a, -1.1, -.75))) + penalty(a);
        if (cost < best) {
            best = cost;
            result = a;
        }
    }
    return result;
}

void Controller::steer(double dt, QPointF goal, QPointF motion)
{
    QPointF delta = goal - root;
    double distance = length(delta), v = projectedLength(motion);
    if (!reversing && reverseDistance > 7 && v > 110 && !focus && !turn) reversing = true;
    if (reversing && (v < 70 || focus || dot(delta, motion) > .3 * reach * length(motion))) reversing = false;
    double fast = smooth(150, 420, v);
    QPointF lead = delta + limit(motion * (mix(.045, .115, fast) * (1 - focus)), 1.6 * reach);
    if (turn)
        desired = wrap(desired + clamp(wrap(turn->angle - desired), -turn->rate * dt, turn->rate * dt));
    else if (reversing)
        desired = angle(motion);
    else if (focus < .3 && length(lead) > mix(.45, .2, fast) * reach)
        desired = angle(lead);
    double diff = wrap(desired - yaw);
    if (std::abs(diff) > 2.6 && !turnSide) turnSide = std::sin(yaw) > 0 ? -1 : 1;
    if (std::abs(diff) > 2.4 && turnSide && sign(diff) != turnSide)
        diff += tau * turnSide;
    else
        turnSide = std::abs(diff) > .6 ? sign(diff) : 0;
    angular = clamp(angular + (441 * diff - 42 * angular) * dt, -17, 17);
    yaw = wrap(yaw + angular * dt);
    QPointF forward = heading(yaw);
    if (turn)
        root += limit(delta - forward * reach, 700 * dt);
    else if (distance > reach) {
        double extra = distance - reach, remaining;
        if (dash) {
            dash->maximum = std::max(dash->maximum, extra / .35);
            dash->speed
                = std::min({dash->speed + dash->maximum / .07 * dt, dash->maximum, extra / .055 + 40});
            remaining = std::max(0., extra - dash->speed * dt);
            if (remaining < 5) dash.reset();
        } else
            remaining = std::min(extra * std::exp(-dt / .026), 34.);
        root += delta * ((extra - remaining) / distance);
    } else
        dash.reset();
    if (turn || dash) return;
    delta = goal - root;
    distance = length(delta);
    double alignment = distance < .45 * reach ? 1 : smooth(-.1, .7, dot(delta, forward) / distance);
    QPointF error = delta - forward * reach;
    double d = length(error);
    double reverse = smooth(4, 13, reverseDistance) * (1 - smooth(95, 125, v));
    double along = dot(motion, forward);
    if (d > 1e-6) {
        double rate = 200 * d / projectedLength(error) * alignment * (1 - .92 * smooth(260, 700, v))
            * (distance < reach + .5 ? 1 : .4) * (reversing ? .15 : 1);
        double step = (1 - .85 * reverse * smooth(4, 25, -along)) * std::min(d * ease(dt, .06), rate * dt);
        root += error * (step / d);
    }
    if (along < -4) {
        reverseDistance = std::min(60., reverseDistance - along * dt * projectedLength(forward));
        double across = dot(motion, normal(forward));
        if (std::abs(across) > .3 * v) {
            if (reverseDistance < 10) sidestep = across > 0 ? -1 : 1;
        } else if (!sidestep)
            sidestep = forward.x() > 0 ? 1 : -1;
        root += normal(forward) * (std::min(5.5 * reverse * -along, 430.) * dt * sidestep);
    } else {
        reverseDistance = std::max(0., reverseDistance - 40 * dt - std::max(0., along) * dt);
        if (!reverseDistance) sidestep = 0;
    }
}

void Controller::advance(double dt, double offset, double v, bool moved)
{
    if (gesture.count && now - lastStroke > 350) gesture = {};
    if (now - lastStroke > 350 && now > cooldown && !spinning(action.clip)) {
        armed = true;
        played = false;
    }
    if (hold) {
        quiet = 0;
        if (now > hold->until) drop();
    }
    if (pendingGesture) {
        Clip c = *pendingGesture;
        pendingGesture.reset();
        if (c != Clip::Purr || action.clip != Clip::SpinFall) {
            paw.reset();
            queue.clear();
            waiting.clear();
            turn.reset();
            circle.reset();
            dash.reset();
            change(c, .1);
            action.center = focus > 0 ? focusCenter : target;
            action.span = (gesture.span ? gesture.span : 40) / scale;
            if (c == Clip::Purr) armed = true;
            played = true;
        }
    }
    wheel.rate = mix(wheel.rate, now < wheel.demo ? 1800 : std::abs(wheel.delta) / dt, ease(dt, .14));
    wheel.delta = 0;
    bool rolling = now < wheel.until;
    if (rolling && action.clip != Clip::Roll && action.clip != Clip::SpinFall && !paw && waiting.empty()
        && !hold) {
        circle.reset();
        turn.reset();
        pendingRest.reset();
        change(Clip::Roll, .15);
        if (!dash && speed < 20) turn = Turn {65 * deg * (std::sin(yaw) > 0 ? 1 : -1), 260 / reach};
    }
    Clip c = action.clip;
    if (spinning(c)) {
        action.t += dt / duration(c);
        quiet = 0;
        restPoint = pointer;
        if (c == Clip::SpinFall) {
            if (action.t >= 1) {
                idle(.12);
                cooldown = now + 1200;
                armed = false;
                if (length(ground(pointer) - root) > reach + 30) runToPointer();
            }
        } else {
            action.far = length(ground(pointer) - action.center) > std::max(80., action.span * 1.2)
                ? action.far + dt
                : 0;
            if (action.t >= 1 || action.far > .14) {
                idle(action.far > .14 ? .14 : .1);
                nextPurr = now + 1200;
            }
        }
    } else if (c == Clip::Wake) {
        bool fast = !action.full;
        action.t += dt / (fast ? .26 / risingPhase() : duration(c));
        bool done = action.t >= (fast ? risingPhase() : 1);
        if (action.full && (offset > std::max(26., threshold) || (v > 260 && offset > threshold + 8)))
            wake(true);
        if (done) {
            idle(fast ? .18 : .05);
            resetTimer();
        }
    } else if (resting(c)) {
        action.t += dt / duration(c);
        if (moved)
            wake(offset > 26 || v > 260);
        else if (c == Clip::LieDown && action.t >= 1)
            change(Clip::Sleep, .05);
        else if (c == Clip::Sit && quiet > 2.2)
            change(Clip::LieDown, .12, sittingPhase());
    } else if (c == Clip::Loading)
        action.t += dt / duration(c);
    else if (c == Clip::Roll) {
        quiet = 0;
        double rate = rolling ? wheel.side * mix(1.15, 3., smooth(250, 4500, wheel.rate))
                              : (action.rate < 0 ? -1 : 1) * std::max(std::abs(action.rate), 3.3);
        action.rate = mix(action.rate, rate, ease(dt, .07));
        double before = std::floor(action.t - .9);
        action.t += action.rate * dt;
        action.progress += std::abs(action.rate) * dt;
        if (!rolling && before != std::floor(action.t - .9) && action.progress > .6) {
            idle(.26);
            resetTimer();
        }
    }
    if (moved && action.clip != Clip::Wake) {
        resetTimer();
        turn.reset();
    }
    if (paw || dash || circle) quiet = std::min(quiet, .05);
}

QPointF Controller::follow(double dt, QPointF aim, QPointF motion, bool moved, bool loading)
{
    bool stroking = !hold && gesture.count >= 2 && !spinning(action.clip) && !circle;
    if (stroking) {
        auto center = ground(gesture.center);
        focusCenter = focus < .02 ? center : mix(focusCenter, center, ease(dt, .1));
        if (length(aim - focusCenter) > gesture.span / scale * 1.25 + 40) gesture = {};
    }
    focus = mix(focus, stroking ? 1. : 0., ease(dt, .05));
    if (focus < .003) focus = 0;
    QPointF goal = mix(aim, focusCenter, focus);
    motion *= 1 - focus;
    if (action.clip == Clip::Purr) {
        goal = action.center;
        motion = {};
    }
    if (circle) {
        circle->t += dt;
        double t = clamp(circle->t / circle->duration);
        double a = (t - .35 * std::sin(tau * t) / tau) * tau;
        goal = circle->center + normal(heading(circle->yaw)) * (circle->side * circle->radius)
            + heading(circle->yaw + circle->side * (a - pi / 2)) * circle->radius;
        motion = (goal - target) / dt;
        if (t >= 1) circle.reset();
    }
    if (pendingRest && (moved || action.clip != Clip::Idle)) pendingRest.reset();
    if (pendingRest && !turn && length(aim - root - heading(yaw) * reach) < 6) {
        double face = restingYaw();
        if (std::abs(wrap(face - yaw)) > .05)
            turn = Turn {face, 150 / reach};
        else
            rest(*pendingRest);
    }
    bool free
        = action.clip == Clip::Idle && !hold && !paw && !dash && !focus && gait == Clip::Idle && !pendingRest;
    if (free && !turn && quiet > (loading ? .2 : .5)) {
        double face = restingYaw();
        if (std::abs(wrap(face - yaw)) > .25) turn = Turn {face, 95 / reach};
    }
    if (free && !turn && call && call->t < .5 && std::cos(yaw) < .45) turn = Turn {restingYaw(), 330 / reach};
    if (turn && (std::abs(wrap(turn->angle - yaw)) < .03 || paw)) turn.reset();
    if (action.clip == Clip::SpinFall && action.t > .05 && action.t < .4) {
        yaw = wrap(yaw + wrap(-pi / 4 - yaw) * clamp(dt / (.4 - action.t) / duration(Clip::SpinFall)));
        desired = yaw;
    }
    if (action.clip != Clip::SpinFall && !resting(action.clip)
        && !(action.clip == Clip::Wake && action.full)) {
        int steps = std::max(1, int(std::ceil(dt / .006)));
        QPointF start = root;
        for (int i = 1; i <= steps; ++i)
            steer(dt / steps, mix(target, goal, double(i) / steps), motion);
        velocity = (root - start) / dt;
    } else {
        velocity = {};
        angular *= std::exp(-dt / .05);
    }
    target = goal;
    auto dir = heading(yaw);
    speed = mix(speed, std::hypot(dot(velocity, dir), .45 * dot(velocity, normal(dir))), ease(dt, .045));
    if (!waiting.empty() && (!dash || (length(aim - root) - reach) / std::max(dash->speed, 1.) < .07)) {
        for (auto c : waiting)
            queuePaw(c);
        waiting.clear();
    }
    walkStretch = walk(dt);
    if (free && action.clip == Clip::Idle && !paw && waiting.empty() && !dash && !circle && !turn && !focus
        && gait == Clip::Idle && !pendingRest) {
        if (loading) {
            if (quiet > .22) change(Clip::Loading, .3);
        } else if (quiet > 1)
            change(Clip::Sit, .34);
    }
    if (action.clip == Clip::Loading) {
        if (moved)
            idle(.16);
        else if (!loading) {
            change(Clip::Sit, .2, fract(action.t));
            quiet = std::max(quiet, 1.);
        }
    }
    return motion;
}

double Controller::matchFeet(Clip clip) const
{
    if (!initialized) return 0;
    double best = 1e9, result = 0;
    for (int i = 0; i < 24; ++i) {
        auto pose = sample(clip, i / 24.);
        double cost = 0;
        for (int j = 0; j < 4; ++j) {
            const auto &f = planted[j];
            cost += sq(dot(f.point - root, heading(yaw)) - pose[legs[j] + 2])
                + 2 * sq(f.y - pose[legs[j] + 1]);
        }
        if (cost < best) {
            best = cost;
            result = i / 24.;
        }
    }
    return result;
}

double Controller::walk(double dt)
{
    double stride = 1, lift = 0;
    slip = 0;
    if (action.clip == Clip::Idle) {
        Clip old = gait;
        QPointF dir = heading(yaw);
        double v = speed * std::hypot(dir.x(), dir.y() * .72);
        if (hold && gait == Clip::Run) gait = Clip::Walk;
        slowTime = v < 9 ? slowTime + dt : 0;
        if (gait == Clip::Run) {
            if (v < 130) gait = v < 20 ? Clip::Idle : Clip::Walk;
        } else if (v > 185 && !hold && (fastTime += dt) > .07 * (1 - smooth(190, 290, v)))
            gait = Clip::Run;
        else if (gait == Clip::Walk) {
            if (slowTime > .05) gait = Clip::Idle;
        } else if (v > 20 && !turn)
            gait = Clip::Walk;
        if (v <= 185) fastTime = 0;
        if (gait != old) {
            if (gait == Clip::Idle) {
                idlePhase = 0;
                transition = {.17};
            } else {
                phase = matchFeet(gait);
                transition = {old == Clip::Idle ? .13 : .11};
            }
        }
        if (gait == Clip::Idle)
            idlePhase += dt / duration(Clip::Idle);
        else {
            const auto &facts = cycle(gait);
            bool run = gait == Clip::Run;
            double along = dot(velocity, dir);
            stride = clamp(speed / (facts.stride * (run ? 2.9 : 2.4)), 1, mix(1.32, 1.8, sq(sq(dir.y()))));
            double rate = (std::abs(along) > .4 * length(velocity) ? along : 0) / (facts.stride * stride);
            double limit = (run ? 4.6 : 3.5) * 1.02;
            slip = run ? smooth(1, 1.25, std::abs(rate) / limit) : 0;
            if (slip > 0) {
                double ratio = clamp(std::abs(rate) / limit, 1, 4), flight = facts.air[int(phase * 72) % 72];
                rate = sign(rate)
                    * (flight >= 0 ? mix(limit, 2.7, smooth(1, 2, ratio))
                                   : limit * mix(1., 1.45, smooth(1, 2, ratio)));
                if (flight >= 0) lift = std::sin(pi * flight) * 9 * smooth(1, 2.4, ratio);
            } else
                rate = clamp(rate, -limit, limit);
            if (run && std::abs(rate) < 1.6 && rate >= -.3) rate = 1.6;
            phase = fract(phase + rate * dt);
        }
    }
    air = mix(air, lift, ease(dt, .03));
    return stride;
}

bool Controller::reaching(int leg) const
{
    if (leg >= 2) return false;
    if (!paw) return hold && hold->weight > .02;
    return paw->clip == Clip::PawBoth || paw->clip == (leg ? Clip::PawRight : Clip::PawLeft);
}

void Controller::applyPaw(Pose &p, double dt)
{
    paw->t += dt / duration(paw->clip) * (queue.empty() ? 1 : 1.7) * (paw->t < hitPhase ? 1 : 1.25);
    if (paw->t >= hitPhase && !paw->reached) {
        paw->reached = paw->impact = true;
        paw->point = target;
    }
    if (!queue.empty() && paw->reached && !paw->impact && paw->t > hitPhase + .08) {
        paw.emplace(queue.front());
        queue.pop_front();
        paw->t = .1;
        paw->chained = true;
        transition = {.07};
    }
    if (paw->t >= 1) {
        paw.reset();
        quiet = 0;
        return;
    }
    auto swing = sample(paw->clip, paw->t, yaw), start = sample(paw->clip, 0, yaw);
    double moving = gait == Clip::Idle ? 0 : 1;
    paw->moving = paw->moving < 0 ? moving : mix(paw->moving, moving, ease(dt, .05));
    double f = (paw->chained ? 1 : smooth(0, .1, paw->t)) * (1 - smooth(.76, 1, paw->t));
    for (int i = 0; i < FxPhase; ++i) {
        if (i >= SpinnerAlpha && i <= ShadowScale) continue;
        if (i >= LegFLX && i < LegBLX && reaching((i - LegFLX) / 4)) {
            p[i] = mix(p[i], swing[i], f);
            continue;
        }
        double damping = i < PelvisX        ? .6
            : i < ChestX                    ? .55
            : i < HeadX                     ? .3
            : (i >= LegFLX && i < TailLift) ? 1
            : i >= FxZzz                    ? 0
                                            : .15;
        p[i] += (swing[i] - start[i]) * (1 - damping * paw->moving);
    }
}

void Controller::overlay(Pose &p, double dt, QPointF aim)
{
    if (paw) applyPaw(p, dt);
    if (hold) {
        bool close = !dash && length(aim - root) < reach + 34;
        hold->t += dt;
        hold->weight
            = mix(hold->weight, hold->on && close && action.clip == Clip::Idle ? 1. : 0., ease(dt, .075));
        if (action.clip == Clip::SpinFall || (!hold->on && hold->weight < .01))
            hold.reset();
        else {
            auto reachPose = stretch(fract(hold->t / duration(Clip::Stretch)), hold->height);
            double w = hold->weight;
            for (int i = PelvisX; i <= TailGround; ++i) {
                if (i >= LegBLX && i < TailLift) continue;
                double a = i < ChestX ? .85 : i < EarLPitch || i >= TailLift ? .9 : 1;
                p[i] = mix(p[i], reachPose[i], a * w);
            }
            p[LegBLZ] -= 5 * w;
            p[LegBRZ] -= 5 * w;
        }
    }
    if (call) {
        call->t += dt / duration(Clip::Meow);
        call->clock += dt;
        call->loud = mix(call->loud, call->target, ease(dt, .05));
        quiet = std::min(quiet, .1);
        if (call->t >= 1 || action.clip == Clip::SpinFall)
            call.reset();
        else
            applyMeow(p, meowEnvelope(call->t), call->clock, call->loud);
    }
}

void Controller::blend(Pose &p, double dt)
{
    auto &b = transition;
    if (b.duration > 0) {
        auto weights = [](double duration, double time) {
            double t = clamp(time / duration), t3 = t * t * t, t4 = t3 * t, t5 = t4 * t;
            return QPointF(1 - 10 * t3 + 15 * t4 - 6 * t5, (t - 6 * t3 + 8 * t4 - 3 * t5) * duration);
        };
        auto body = weights(b.duration, b.t + dt), tail = weights(b.duration * 1.6, b.t + dt);
        for (int i = 0; i < ChannelCount; ++i) {
            if (i == EyesPhase || i == FxPhase || i == SpinnerPhase || i == SpinnerAlpha) continue;
            if (!b.t) {
                double offset = current[i] - p[i], delta = current[i] - previous[i];
                if (i == RootYaw || i == RootRoll || i == RootPitch || i == HeadYaw || i == TailPhase) {
                    offset = wrap(offset);
                    delta = wrap(delta);
                }
                double max = 3 * std::abs(offset) / b.duration * (delta * offset > 0 ? .5 : 1);
                b.offset[i] = offset;
                b.velocity[i] = clamp(delta / lastDt, -max, max);
            }
            auto w = i >= TailLift && i <= TailGround ? tail : body;
            p[i] += b.offset[i] * w.x() + b.velocity[i] * w.y();
        }
        b.t += dt;
        if (b.t >= b.duration * 1.6) b.duration = 0;
        previous = current;
        current = p;
        for (int i = FxZzz; i <= FxLoud; ++i)
            p[i] = clamp(p[i]);
        for (int i : {EyesOpen, EyesHappy, EyesDizzy})
            p[i] = clamp(p[i]);
        for (int i : legs) {
            p[i + 3] = clamp(p[i + 3]);
            if (!p[RootRoll]) p[i + 1] = std::max(0., p[i + 1]);
        }
    } else {
        previous = current;
        current = p;
    }
    lastDt = dt;
}

void Controller::dynamics(Pose &p, double dt, QPointF aim, QPointF motion)
{
    bool active = action.clip == Clip::Idle;
    weight = mix(weight,
        active                                                         ? 1.
            : action.clip == Clip::Sit || action.clip == Clip::Loading ? .25
                                                                       : 0.,
        ease(dt, .09));
    double h = dt / 4;
    for (int i = 0; i < 4; ++i) {
        filtered = mix(filtered, velocity, ease(h, .03));
        accel += ((filtered - lag) * 300 - accel * 17) * h;
        lag += accel * h;
        tailSpeed += ((clamp(angular, -9, 9) * .075 - tail) * 210 - tailSpeed * 13) * h;
        tail += tailSpeed * h;
    }
    auto soften = [](double x, double limit) { return limit * std::tanh(x / limit); };
    auto dir = heading(yaw);
    double push = soften(dot(lag - filtered, dir) * .02, 6) * weight;
    double side = soften(dot(lag - filtered, normal(dir)) * .016, 4) * weight;
    p[PelvisZ] += push * .4;
    p[ChestZ] += push * .8;
    p[HeadZ] += push * 1.35;
    p[HeadY] -= std::abs(push) * .3;
    p[ChestY] -= std::abs(push) * .15;
    p[HeadPitch] += push * .022;
    p[PelvisX] += side * .3;
    p[ChestX] += side * .6;
    p[HeadX] += side * 1.1;
    p[HeadRoll] -= side * .02;
    for (int ear : {EarLPitch, EarRPitch})
        p[ear] += std::max(0., -push) * .02;
    double sway = soften(tail, .75) * weight;
    p[TailSide] -= sway * .6;
    p[TailCurlSide] -= sway * 1.5;
    p[TailCurlUp] += soften(push * .05, .3);
    QPointF delta = aim + motion * .12 - root, eyes;
    double distance = length(delta), face = 0;
    if (active && distance > .5 * reach) {
        double diff = wrap(angle(delta) - yaw);
        face = clamp(diff, -.85, .85) * (std::abs(diff) > 2.6 ? .3 : 1);
        eyes = {clamp(diff * 1.4, -1, 1), -clamp((reach - distance) / reach, 0, .6) - (paw ? .35 : 0)};
    }
    look = mix(look, face * .8, ease(dt, .055));
    gaze = mix(gaze, eyes, ease(dt, .055));
    p[HeadYaw] += look * weight;
    p[HeadRoll] -= look * .12 * weight;
    p[EyesLookX] = clamp(p[EyesLookX] + gaze.x() * weight, -1, 1);
    p[EyesLookY] = clamp(p[EyesLookY] + gaze.y() * weight, -1, 1);
}

void Controller::feet(Pose &p, double dt, double lift)
{
    auto dir = heading(yaw + p[RootYaw]), base = root + QPointF(p[RootX], p[RootZ]);
    bool raised = lift > 1.2
        || !(action.clip == Clip::Idle || action.clip == Clip::Sit || action.clip == Clip::Loading);
    int stepping = 0;
    for (auto &f : planted)
        if (f.step) ++stepping;
    double period = clamp(.17 - (projectedLength(velocity) + std::abs(angular) * 20) * .0002, .09, .17);
    std::vector<std::pair<double, int>> candidates;
    for (int i = 0; i < 4; ++i) {
        int k = legs[i];
        auto &f = planted[i];
        f.base = base + normal(dir) * p[k] + dir * p[k + 2];
        f.curl = p[k + 3];
        if (!initialized) f.point = f.base;
        if (raised || p[k + 1] > .9 || reaching(i)) {
            f.step.reset();
            f.down = false;
            double decay = std::exp(-dt / (reaching(i) ? .03 : raised ? .05 : .04));
            f.offset *= decay;
            f.height *= decay;
        } else if (f.step) {
            auto &s = *f.step;
            bool fresh = !s.t;
            s.t = clamp(s.t + dt / s.duration);
            QPointF goal = f.base
                + QPointF(clamp(velocity.x() * s.duration * .6, -14, 14),
                    clamp(velocity.y() * s.duration * .6, -14, 14));
            s.goal = mix(s.goal, goal, fresh ? 1 : 1 - smooth(.35, .7, s.t));
            f.offset = mix(s.start, s.goal, smooth(0, 1, s.t)) - f.base;
            f.height = s.height * std::sin(pi * s.t);
            f.curl = std::max(f.curl, .5 * std::sin(pi * s.t));
            if (s.t >= 1) {
                f.step.reset();
                f.down = true;
                f.height = 0;
            }
        } else {
            if (f.down) f.offset = f.point - f.base;
            f.down = true;
            f.height *= std::exp(-dt / .03);
            if (slip > 0 && gait != Clip::Idle) f.offset *= std::exp(-dt / .05 * slip);
            candidates.emplace_back(projectedLength(f.offset), i);
        }
    }
    // Correct the most displaced foot first while its opposite leg supports the body.
    std::stable_sort(candidates.begin(), candidates.end(), [](auto a, auto b) { return a.first > b.first; });
    double minStep = speed < 14 && std::abs(angular) < .6 && gait == Clip::Idle ? 2.2 : 9;
    double maxStep = 17 * (gait == Clip::Run ? 1.4 : 1);
    for (auto [d, i] : candidates) {
        if (d > maxStep || (d > minStep && stepping < 2 && !planted[i ^ 1].step)) {
            auto &f = planted[i];
            f.step = Step {0, period * (d > maxStep ? .75 : 1), clamp(3 + d * .35, 3, 9), f.point, {}};
            ++stepping;
        }
    }
    for (int i = 0; i < 4; ++i) {
        int k = legs[i];
        auto &f = planted[i];
        f.point = f.base + f.offset;
        if (reaching(i)) {
            QPointF offset;
            auto forward = heading(yaw);
            double lean = .15;
            if (paw) {
                auto contact = sample(paw->clip, hitPhase, yaw);
                bool both = paw->clip == Clip::PawBoth;
                QPointF center
                    = root + normal(forward) * (both ? 0 : contact[k]) + forward * (contact[k + 2] + 1.8);
                offset = limit((paw->reached ? paw->point : target) - center, 26)
                    * (smooth(.12, hitPhase, paw->t) * (1 - smooth(.56, .86, paw->t)));
                lean = both ? .125 : .25;
            } else {
                QPointF center = root + forward * reach;
                offset = limit(target - center, 26);
                hold->point = center + offset;
                offset *= hold->weight;
            }
            f.point += offset;
            p[ChestX] += dot(offset, normal(forward)) * lean;
            p[ChestZ] += dot(offset, forward) * lean;
        }
        f.y = p[k + 1] + f.height;
        p[k] = dot(f.point - base, normal(dir));
        p[k + 2] = dot(f.point - base, dir);
        p[k + 1] = f.y;
        p[k + 3] = f.curl;
    }
    initialized = true;
}

Clip Controller::visibleClip(bool loading) const
{
    if (action.clip == Clip::SpinFall) return action.clip;
    if (paw) return paw->clip;
    if (hold && hold->on) return Clip::Stretch;
    if (call) return Clip::Meow;
    if (action.clip == Clip::Purr || action.clip == Clip::Roll) return action.clip;
    if (loading) return Clip::Loading;
    if (action.clip == Clip::Idle) return turn ? Clip::Walk : gait;
    return action.clip;
}

Frame Controller::update(double dt, double ms)
{
    now = ms;
    auto motion = pointerSpeed();
    double offset = length(pointer - restPoint);
    quiet += dt;
    Clip start = action.clip;
    bool moved = offset > std::max(threshold,
                     start == Clip::Sleep || start == Clip::LieDown ? 5.
                         : resting(start)                           ? 3.5
                                                                    : 2.5);
    advance(dt, offset, length(motion), moved);
    bool loading = now < loadingUntil;
    if (hold) hold->shift = mix(hold->shift, hold->on ? hold->offset : 0., ease(dt, .06));
    QPointF aim = ground(pointer + QPointF(0, hold ? hold->shift : 0));
    motion = follow(dt, aim, ground(motion), moved, loading);
    Clip c = action.clip;
    Pose p;
    if (c == Clip::Idle) {
        p = sample(gait, gait == Clip::Idle ? fract(idlePhase) : phase);
        if (walkStretch > 1) {
            const auto &facts = cycle(gait);
            for (int i = 0; i < 4; ++i)
                p[legs[i] + 2] = mix(facts.middle[i], p[legs[i] + 2], walkStretch);
        }
    } else {
        bool loop = c == Clip::Roll || c == Clip::Sit || c == Clip::Sleep || c == Clip::Loading;
        p = sample(c, loop ? fract(action.t) : clamp(action.t), yaw);
    }
    overlay(p, dt, aim);
    blend(p, dt);
    fxPhase = c == Clip::Sleep || spinning(c) ? p[FxPhase] : fract(fxPhase + dt * .35);
    p[FxPhase] = fxPhase;
    if (c == Clip::SpinFall)
        eyePhase = p[EyesPhase];
    else
        p[EyesPhase] = eyePhase;
    loadingAlpha = mix(loadingAlpha, loading ? 1. : 0., ease(dt, .06));
    if (loadingAlpha < .004) {
        loadingAlpha = 0;
        spin = 0;
    } else
        spin += dt * 1.25;
    p[SpinnerAlpha] = clamp(loadingAlpha * 1.02);
    p[SpinnerPhase] = fract(.75 + spin);
    dynamics(p, dt, aim, motion);
    wakeJump = std::max(0., wakeJump - dt / .3);
    double lift
        = air + 11 * std::sin(pi * wakeJump) + (c == Clip::Idle ? 4.5 * smooth(9, 15, std::abs(angular)) : 0);
    if (lift > 0) {
        p[RootY] += lift;
        p[ShadowScale] *= 1 - .012 * lift;
        p[ShadowAlpha] *= 1 - .015 * lift;
    }
    feet(p, dt, lift);
    p[RootYaw] += yaw;
    Frame result;
    result.pose = p;
    result.origin = screen(root);
    result.hotspot = pointer;
    result.heading = yaw;
    if (hold && hold->weight > .02) {
        result.grip = screen(hold->point);
        result.gripWeight = hold->weight;
    }
    result.away = length(screen(root + heading(yaw) * reach) - pointer);
    result.state = visibleClip(loading);
    if (visible != result.state) {
        if (changed) changed(result.state, visible);
        visible = result.state;
    }
    if (paw && paw->impact) {
        paw->impact = false;
        if (hit) hit(paw->clip, pointer);
    }
    return result;
}
} // namespace Cat
