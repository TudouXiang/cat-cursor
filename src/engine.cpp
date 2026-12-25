#include "engine.h"
#include "render/painting.h"
#include <QPainterPath>
#include <QRandomGenerator>

using namespace Cat;

namespace {
QPointF ground(QPointF p)
{
    return {p.x(), p.y() / viewSin};
}
} // namespace

void Layer::begin(QPainter &p, QRectF rect, double ratio)
{
    origin = rect.topLeft().toPoint();
    QSize size(qCeil(rect.width() * ratio), qCeil(rect.height() * ratio));
    if (image.size() != size) image = QImage(size, QImage::Format_ARGB32_Premultiplied);
    image.setDevicePixelRatio(ratio);
    image.fill(Qt::transparent);
    p.begin(&image);
    p.setRenderHint(QPainter::Antialiasing);
    p.translate(-origin);
}

void Engine::switchScreen()
{
    cancelDemo();
    controller.reset();
    lastPointer.reset();
    previousBody.reset();
    drag.reset();
    carryInFront = false;
    size = {};
    ripples.clear();
}

void Engine::configure(QSizeF bounds, double zoom, double ratio)
{
    bool reset = bounds != size;
    size = bounds;
    scale = zoom;
    pixelRatio = ratio;
    ball.resize(size, scale, reset);
    if (controller) controller->configure(size, scale);
}

void Engine::setYarn(bool enabled)
{
    cancelDemo();
    release(lastTime);
    showYarn = enabled;
    previousBody.reset();
    if (enabled && size.isValid()) ball.resize(size, scale, true);
}

void Engine::initialize(QPointF point)
{
    controller.emplace(point, size, scale);
    controller->hit = [this](Clip clip, QPointF pos) { onHit(clip, pos); };
    controller->changed = [this](Clip clip, Clip previous) {
        if (clip == Clip::Stretch) play("rub");
        if (previous == Clip::Stretch && clip != Clip::SpinFall) play("drop");
        if (clip == Clip::SpinFall) play("fall");
        if (clip == Clip::Sleep) sleepUntil = lastTime + 14000;
    };
    controller->voice = [this](double loud) {
        bool full = loud > .5;
        if (lastTime - lastMeow < (full ? 700 : 350)) return;
        lastMeow = lastTime;
        play(QString(full ? "meow%1" : "mew%1").arg(1 + QRandomGenerator::global()->bounded(full ? 4 : 2)));
    };
}

void Engine::play(const QString &name, int loops)
{
    if (sound) sound(name, loops);
}

void Engine::soundLoop()
{
    QString next;
    if (model.state == Clip::Roll) next = "roll";
    if (model.state == Clip::Purr) next = "purr";
    if (model.state == Clip::Sleep && lastTime < sleepUntil) next = "sleep";
    if (next == loop) return;
    if (!loop.isEmpty()) play(loop, 0);
    if (!next.isEmpty()) play(next, -1);
    loop = next;
}

void Engine::onHit(Clip side, QPointF point)
{
    bool both = side == Clip::PawBoth;
    play(both ? "pats" : "pat");
    ripples.push_back({point, lastTime, scale * (both ? 1.4 : 1)});
    auto delta = ball.pos - ground(point);
    double distance = length(delta);
    if (!showYarn || (distance > ball.radius + 26 * scale && length(point - ball.center()) >= ball.radius))
        return;
    double yaw = model.pose[RootYaw] + (both ? 0 : side == Clip::PawLeft ? -.22 : .22);
    auto dir = unit(heading(yaw) + delta * (distance > 4 ? .45 / distance : 0));
    ball.velocity *= .2;
    ball.push(dir * ((760 + 160 * scale) * (both ? 1.4 : 1)), 210);
}

QPointF Engine::target(QPointF point) const
{
    return {std::max(53 * scale, std::min(size.width() - 53 * scale, point.x())),
        std::max(88 * scale, std::min(size.height() - 28 * scale, point.y()))};
}

void Engine::aim(QPointF point, double ms)
{
    if (lastPointer && point == *lastPointer) return;
    lastPointer = point;
    controller->move(point, ms);
}

void Engine::grab()
{
    drag->active = controller->grab(ball.radius * 1.45 / scale, ball.radius * viewCos);
    if (!drag->active) drag.reset();
}

void Engine::release(double ms)
{
    if (!drag) return;
    if (drag->active) {
        controller->drop();
        double speed = length(ball.velocity);
        ball.velocity *= speed < 60 ? 0 : std::min(1., 1100 / speed);
    } else
        controller->press(Clip::PawLeft, drag->point, ms);
    drag.reset();
}

void Engine::beginDrag(QPointF point, double ms)
{
    if (!controller) return;
    cancelDemo();
    drag = Drag {point, ms};
    aim(point, ms);
}

void Engine::button(int code, QPointF point, double ms)
{
    if (!controller) return;
    if (code == -1) {
        release(ms);
        return;
    }
    cancelDemo();
    if (code >= 4)
        controller->scroll(code % 2 ? 120 : -120, ms);
    else
        controller->press(code == 2 ? Clip::PawBoth
                : code == 3         ? Clip::PawRight
                                    : Clip::PawLeft,
            target(point), ms);
}

void Engine::bump(double dt)
{
    QPointF pos = ground(model.origin);
    auto delta = ball.pos - pos - heading(model.pose[RootYaw]) * (6 * scale);
    auto speed = previousBody ? (pos - *previousBody) / dt : QPointF {};
    previousBody = pos;
    double overlap = 13 * scale + ball.radius - length(delta);
    if (overlap <= 0 || ball.height > ball.radius * 1.5) return;
    auto dir = unit(delta);
    double impulse = dot(speed - ball.velocity, dir);
    ball.pos += dir * overlap;
    if (impulse > 0) ball.push(dir * (impulse * 1.12), impulse > 500 ? 90 : 0);
}

void Engine::updateYarn(double dt)
{
    bool held = drag && drag->active;
    if (held) {
        auto goal = ground(model.hotspot + QPointF(0, ball.radius * viewCos));
        auto grip = ground(model.grip) + heading(model.pose[RootYaw]) * (ball.radius * .85);
        double t = std::max(1 - std::exp(-dt / .035), clamp((lastTime - drag->at) / 300));
        ball.carry(mix(ball.pos, mix(goal, grip, model.gripWeight), t), dt);
    }
    if (held || length(model.hotspot - ball.center()) < ball.radius + 34)
        previousBody.reset();
    else
        bump(dt);
    bool beside = length(ball.pos - ground(model.origin)) < 30 * scale + ball.radius;
    carryInFront = (held && model.gripWeight) || (carryInFront && (model.gripWeight || beside));
    ball.step(dt, held);
    ballCenter = ball.center().toPoint();
    ballRadius = qRound(ball.radius);
    yarnInFront = !carryInFront && ball.pos.y() * viewSin > model.origin.y();
    auto box = ball.bounds();
    QPainter p;
    yarn.begin(p,
        {std::floor(box.left()), std::floor(box.top()), std::ceil(box.width()) + 2,
            std::ceil(box.height()) + 2},
        pixelRatio);
    ball.draw(p);
}

void Engine::drawCat()
{
    while (!ripples.empty() && lastTime - ripples.front().at >= 500)
        ripples.pop_front();
    QPainter p;
    const QRectF bounds(model.origin - QPointF(119, 170) * scale, QSizeF(238, 245) * scale);
    cat.begin(p, bounds, pixelRatio);
    for (auto &ring : ripples) {
        double fade = clamp(1 - (lastTime - ring.at) / 500);
        double r = ring.scale * (8 + 34 * (1 - fade * fade * fade));
        QPainterPath path;
        path.addEllipse(ring.point, r, r * viewSin);
        // The ripple stays at the click while the layer follows the cat.
        const double margin
            = std::min({ring.point.x() - bounds.left() - r, bounds.right() - ring.point.x() - r,
                ring.point.y() - bounds.top() - r * viewSin, bounds.bottom() - ring.point.y() - r * viewSin});
        ring.visibility = std::min(ring.visibility, smooth(3, 3 + 12 * scale, margin));
        p.setOpacity(fade * ring.visibility);
        p.fillPath(path, QColor(0, 0, 0, 18));
        p.strokePath(path, QPen(QColor(0xf6f6f3), 2.5 * fade + .5));
    }
    p.setOpacity(1);
    paintCat(p, model.pose, model.origin, scale, orange, {{0, 0}, size});
}

void Engine::frame(double ms, QPointF point)
{
    double dt = clamp((ms - lastTime) / 1000, .001, .05);
    lastTime = ms;
    auto goal = target(point);
    if (!controller) initialize(goal);
    if (drag && !drag->active && (length(drag->point - point) > 4 || ms - drag->at > 220)) grab();
    if (demo)
        demoFrame();
    else if (drag || (showYarn && length(point - ball.center()) < ball.radius + 14))
        aim(point, ms);
    else
        aim(goal, ms);
    model = controller->update(dt, ms);
    if (showYarn) updateYarn(dt);
    drawCat();
    soundLoop();
    state = clipName(model.state);
}

void Engine::startDemo()
{
    if (!controller) return;
    cancelDemo();
    controller->endLoading();
    demo.emplace(lastTime);
    controller->leave();
}

void Engine::act(Clip clip)
{
    if (!controller) return;
    if (clip == Clip::Stretch && showYarn) {
        startDemo();
        demo->solo = true;
        demo->toyStart = lastTime;
    } else {
        cancelDemo();
        controller->endLoading();
        controller->trigger(clip);
    }
}

void Engine::softMeow()
{
    if (!controller) return;
    cancelDemo();
    controller->endLoading();
    controller->meow(0);
}

void Engine::cancelDemo()
{
    if (!demo) return;
    if (demo->toyStart) release(lastTime);
    demo.reset();
    lastPointer.reset();
    controller->endLoading();
    controller->leave();
}

void Engine::playWithYarn()
{
    if (!drag) {
        demo->toy = ball.center();
        aim(demo->toy, lastTime);
        bool approaching = length(model.hotspot - demo->toy) > 40 || model.away > 40;
        if (approaching && lastTime - *demo->toyStart < 2500) return;
        drag = Drag {demo->toy, lastTime};
        grab();
        if (!drag) {
            cancelDemo();
            return;
        }
    }
    double elapsed = lastTime - drag->at;
    double angle = smooth(350, 3250, elapsed) * tau;
    double dx = (demo->toy.x() > size.width() / 2 ? -1 : 1) * std::min(300., size.width() / 2);
    double dy = std::min(110., demo->toy.y() * .4), k = (1 - std::cos(angle)) / 2;
    aim(demo->toy + QPointF(dx * k, -dy * (k + .35 * std::sin(angle))), lastTime);
    if (elapsed >= 3600) {
        release(lastTime);
        demo->toyStart.reset();
        if (demo->solo) cancelDemo();
    }
}

void Engine::demoFrame()
{
    static constexpr std::pair<int, Clip> steps[]
        = {{900, Clip::PawLeft}, {1500, Clip::PawRight}, {2200, Clip::PawBoth}, {3000, Clip::Meow},
            {4350, Clip::Roll}, {6650, Clip::Purr}, {9650, Clip::SpinFall}, {13700, Clip::Stretch},
            {19100, Clip::Loading}, {22100, Clip::Sit}, {23400, Clip::LieDown}, {27000, Clip::Wake}};
    if (demo->toyStart) {
        playWithYarn();
        return;
    }
    double t = lastTime - demo->start;
    aim({size.width() * (.5 - .23 * std::max(0., 1 - t / 850)), size.height() * .56}, lastTime);
    if (demo->index < int(std::size(steps)) && t >= steps[demo->index].first) {
        auto clip = steps[demo->index++].second;
        if (clip == Clip::Sit) controller->endLoading();
        if (clip == Clip::Stretch && showYarn)
            demo->toyStart = lastTime;
        else
            controller->trigger(clip);
    }
    if (t >= 30000) cancelDemo();
}
