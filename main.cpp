#include "engine.h"

#include <QActionGroup>
#include <QApplication>
#include <QCommandLineParser>
#include <QCursor>
#include <QElapsedTimer>
#include <QLoggingCategory>
#include <QMenu>
#include <QPainter>
#include <QProcess>
#include <QPropertyAnimation>
#include <QRegularExpression>
#include <QScreen>
#include <QSocketNotifier>
#include <QSoundEffect>
#include <QStandardPaths>
#include <QSystemTrayIcon>
#include <QTimer>
#include <QWidget>

#include <X11/extensions/XInput2.h>
#include <X11/extensions/shape.h>
#include <memory>
#include <vector>

namespace {
using Cat::Clip;
Q_LOGGING_CATEGORY(animation, "catcursor.animation", QtInfoMsg)

bool selectButtons(Display *display)
{
    int opcode, eventBase, errorBase;
    if (!XQueryExtension(display, "XInputExtension", &opcode, &eventBase, &errorBase)) {
        return false;
    }
    int major = 2, minor = 1;
    if (XIQueryVersion(display, &major, &minor) != Success || major < 2) {
        return false;
    }
    unsigned char bits[XIMaskLen(XI_RawButtonRelease)] = {};
    XISetMask(bits, XI_RawButtonPress);
    XISetMask(bits, XI_RawButtonRelease);
    XIEventMask mask{XIAllMasterDevices, sizeof(bits), bits};
    return XISelectEvents(display, DefaultRootWindow(display), &mask, 1) == Success;
}

class Sprite : public QWidget
{
public:
    Sprite(const QString &title, const Layer &frame)
        : QWidget(nullptr, Qt::Tool | Qt::FramelessWindowHint | Qt::X11BypassWindowManagerHint
                               | Qt::WindowStaysOnTopHint | Qt::WindowTransparentForInput
                               | Qt::WindowDoesNotAcceptFocus)
        , layer(frame)
    {
        setWindowTitle(title);
        setAttribute(Qt::WA_TranslucentBackground);
        setAttribute(Qt::WA_ShowWithoutActivating);
    }

    void present(QPoint screenOrigin)
    {
        const QRect next(screenOrigin + layer.origin, layer.image.deviceIndependentSize().toSize());
        if (geometry() != next) {
            setGeometry(next);
        }
        if (!isVisible()) {
            show();
        }
        update();
    }

    // Only the ball can catch a drag. All the pixels around it, including its
    // trailing string, must still pass clicks to the application underneath.
    void setBallInput(QPoint center, int radius)
    {
        const auto ratio = devicePixelRatioF();
        const int r = qRound(radius * ratio);
        const QRect disk((center - layer.origin) * ratio - QPoint(r, r), QSize(2 * r, 2 * r));
        if (disk == inputShape.boundingRect()) return;
        inputShape = QRegion(disk, QRegion::Ellipse);
        std::vector<XRectangle> rows;
        for (const auto &rect : inputShape) {
            rows.push_back({short(rect.x()), short(rect.y()), ushort(rect.width()), ushort(rect.height())});
        }
        auto *display = qApp->nativeInterface<QNativeInterface::QX11Application>()->display();
        XShapeCombineRectangles(display, winId(), ShapeInput, 0, 0, rows.data(), int(rows.size()), ShapeSet, Unsorted);
    }

    bool hit(QPoint global) const
    {
        return isVisible() && inputShape.contains(mapFromGlobal(global) * devicePixelRatioF());
    }

protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter painter(this);
        painter.setCompositionMode(QPainter::CompositionMode_Source);
        painter.drawImage(QPoint(), layer.image);
    }

private:
    const Layer &layer;
    QRegion inputShape;
};

class Sounds : public QObject
{
public:
    void setEnabled(bool on)
    {
        enabled = on;
        for (auto *effect : effects) effect->setMuted(!on);
        if (on && !loop.isEmpty()) play(loop, -1);
    }

    void play(const QString &name, int loops)
    {
        if (loops < 0) loop = name;
        if (loops == 0) loop.clear();
        if (!enabled && (loops != 0 || !effects.contains(name))) return;
        qCDebug(animation).noquote() << "sound" << name << loops;
        auto *&effect = effects[name];
        if (!effect) {
            effect = new QSoundEffect(this);
            effect->setVolume(loops == 1 ? .35f : 0.f);
            effect->setSource(QUrl("qrc:/upstream/sounds/" + name + ".wav"));
            connect(effect, &QSoundEffect::playingChanged, this, [this, effect, name] {
                if (enabled && name == loop && !effect->isPlaying()
                    && effect->status() == QSoundEffect::Ready) {
                    effect->play();
                }
            }, Qt::QueuedConnection);
        }
        if (loops != 1) fade(effect, name, loops);
        if (loops != 0 && !effect->isPlaying()) effect->play();
    }

private:
    // Let the current sample finish silently. Stopping a running QSoundEffect
    // forces a seek on Qt 6.8's sequential playback device.
    static void fade(QSoundEffect *effect, const QString &name, int loops)
    {
        const bool entering = loops < 0;
        const int duration = name == "sleep" ? (entering ? 1200 : 1600)
                           : name == "purr" ? (entering ? 350 : 600)
                                            : (entering ? 80 : 120);
        auto *ramp = new QPropertyAnimation(effect, "volume", effect);
        ramp->setStartValue(effect->volume());
        ramp->setEndValue(entering ? .35f : 0.f);
        ramp->setDuration(duration);
        ramp->start(QAbstractAnimation::DeleteWhenStopped);
    }

    QString loop;
    QHash<QString, QSoundEffect *> effects;
    bool enabled = true;
};

class DesktopPet : public QObject
{
public:
    DesktopPet(Display *display, const QCommandLineParser &options)
        : input(display)
        , xEvents(ConnectionNumber(input), QSocketNotifier::Read)
        , cat("Cat Cursor", engine.cat)
        , yarn("Cat Cursor Yarn", engine.yarn)
        , tray(qApp->windowIcon())
    {
        engine.sound = [this](const QString &name, int loops) { sounds.play(name, loops); };
        clock.start();
        setupMenu(options);
        // Override-redirect menus are stacked by X11, independently of the WM's above hint.
        XSelectInput(input, DefaultRootWindow(input), SubstructureNotifyMask);
        connect(&xEvents, &QSocketNotifier::activated, this, &DesktopPet::readXEvents);
        XFlush(input);
        connect(&timer, &QTimer::timeout, this, &DesktopPet::tick);
        timer.setTimerType(Qt::PreciseTimer);
        timer.start(16);
        tick();
        if (options.isSet("demo")) engine.startDemo();
        watchVolume();
    }

    ~DesktopPet() override
    {
        for (auto *process : {&volumeEvents, &volumeRead}) {
            if (process->state() == QProcess::NotRunning) continue;
            process->disconnect(this);
            process->kill();
            process->waitForFinished();
        }
    }

private:
    void watchVolume()
    {
        const QString pactl = QStandardPaths::findExecutable("pactl");
        if (pactl.isEmpty()) return;
        auto env = QProcessEnvironment::systemEnvironment();
        env.insert("LC_ALL", "C");
        volumeEvents.setProcessEnvironment(env);
        volumeRead.setProcessEnvironment(env);
        volumeRead.setProgram(pactl);
        volumeRead.setArguments({"get-sink-volume", "@DEFAULT_SINK@"});
        connect(&volumeEvents, &QProcess::readyReadStandardOutput, this, [this] {
            while (volumeEvents.canReadLine()) {
                if (volumeEvents.readLine().contains("change' on sink #")) readVolume();
            }
        });
        connect(&volumeRead, &QProcess::finished, this, &DesktopPet::volumeChanged);
        volumeEvents.start(pactl, {"subscribe"});
        readVolume();
    }

    void readVolume()
    {
        volumePending = volumeRead.state() != QProcess::NotRunning;
        if (!volumePending) volumeRead.start();
    }

    void volumeChanged()
    {
        static const QRegularExpression level(R"((\d+)\s*/\s*\d+%)");
        const auto match = level.match(QString::fromLatin1(volumeRead.readAllStandardOutput()));
        if (match.hasMatch()) {
            const int current = match.captured(1).toInt();
            if (volume >= 0 && current != volume) {
                if (current > volume) engine.act(Clip::Meow);
                else engine.softMeow();
            }
            volume = current;
        }
        if (volumePending) readVolume();
    }

    void setupMenu(const QCommandLineParser &options)
    {
        addSwitches(options);
        addSizes();
        addActions();
        menu.addSeparator();
        menu.addAction(tr("退出"), qApp, &QApplication::quit);
        tray.setToolTip(tr("Cat Cursor · 单击喵叫，右键设置"));
        tray.setContextMenu(&menu);
        connect(&tray, &QSystemTrayIcon::activated, this, [this](auto reason) {
            if (reason == QSystemTrayIcon::Trigger) engine.act(Clip::Meow);
        });
        tray.show();
    }

    void addSwitches(const QCommandLineParser &options)
    {
        auto *orange = menu.addAction(tr("橘猫"));
        orange->setCheckable(true);
        connect(orange, &QAction::toggled, this, [this](bool on) {
            engine.setOrange(on);
        });
        orange->setChecked(options.isSet("orange"));
        auto *ball = menu.addAction(tr("毛线球"));
        ball->setCheckable(true);
        connect(ball, &QAction::toggled, this, [this](bool on) {
            showBall = on;
            engine.setYarn(on);
            if (!on) yarn.hide();
        });
        ball->setChecked(!options.isSet("no-yarn"));

        auto *audio = menu.addAction(tr("音效"));
        audio->setCheckable(true);
        audio->setChecked(!options.isSet("mute"));
        sounds.setEnabled(audio->isChecked());
        connect(audio, &QAction::toggled, &sounds, &Sounds::setEnabled);
    }

    void addSizes()
    {
        auto *sizes = menu.addMenu(tr("大小"));
        auto *group = new QActionGroup(sizes);
        for (int percent : {75, 100, 125, 150, 200}) {
            auto *choice = sizes->addAction(QString::number(percent) + "%");
            group->addAction(choice);
            choice->setCheckable(true);
            choice->setChecked(percent == 100);
            connect(choice, &QAction::triggered, this, [this, percent] {
                scale = 1.16 * percent / 100;
                engine.configure(screenBounds.size(), scale, engine.pixelRatio);
            });
        }
    }

    void addActions()
    {
        menu.addSeparator();
        menu.addAction(tr("演示全部动作"), this, [this] { engine.startDemo(); });
        auto *actions = menu.addMenu(tr("逗猫"));
        const std::pair<QString, Clip> clips[] = {
            {tr("走一圈"), Clip::Walk}, {tr("跑一圈"), Clip::Run}, {tr("左爪"), Clip::PawLeft},
            {tr("右爪"), Clip::PawRight}, {tr("双爪"), Clip::PawBoth}, {tr("翻滚"), Clip::Roll},
            {tr("呼噜转圈"), Clip::Purr}, {tr("转晕跌倒"), Clip::SpinFall}, {tr("伸爪玩球"), Clip::Stretch},
            {tr("喵叫"), Clip::Meow}, {tr("加载"), Clip::Loading}, {tr("坐下"), Clip::Sit},
            {tr("趴下"), Clip::LieDown}, {tr("睡觉"), Clip::Sleep}, {tr("醒来"), Clip::Wake}
        };
        for (const auto &[label, clip] : clips) {
            actions->addAction(label, this, [this, value = clip] { engine.act(value); });
        }
    }

    bool needsRestack(const XEvent &event) const
    {
        Window window;
        switch (event.type) {
        case MapNotify: window = event.xmap.window; break;
        case ConfigureNotify: window = event.xconfigure.window; break;
        case CirculateNotify: window = event.xcirculate.window; break;
        default: return false;
        }
        // Moving and restacking our own sprites also generates ConfigureNotify.
        return window != cat.internalWinId() && window != yarn.internalWinId();
    }

    void readXEvents()
    {
        while (XPending(input)) {
            XEvent event;
            XNextEvent(input, &event);
            if (event.type != GenericEvent) {
                if (needsRestack(event)) restackPending = true;
                continue;
            }
            auto &cookie = event.xcookie;
            if (!XGetEventData(input, &cookie)) continue;
            const auto *raw = static_cast<XIRawEvent *>(cookie.data);
            const int code = raw->detail * (cookie.evtype == XI_RawButtonPress ? 1 : -1);
            XFreeEventData(input, &cookie);
            if (code == -1 || (code >= 1 && code <= 7 && !QApplication::activePopupWidget())) {
                dispatchButton(code);
            }
        }
    }

    void dispatchButton(int code)
    {
        if (code > 0 && QGuiApplication::queryKeyboardModifiers().testFlag(Qt::ControlModifier)) {
            if (code >= 4) return;
            if (code == 1) code = 3;
        }
        const auto global = QCursor::pos();
        const auto pos = global - screenBounds.topLeft();
        if (code == 1 && yarn.hit(global)) {
            engine.beginDrag(pos, clock.elapsed());
        } else {
            engine.button(code, pos, clock.elapsed());
        }
    }

    void tick()
    {
        const auto position = QCursor::pos();
        auto *screen = QGuiApplication::screenAt(position);
        if (!screen) return;
        const auto bounds = screen->geometry();
        if (bounds != screenBounds || engine.pixelRatio != screen->devicePixelRatio()) {
            if (screenBounds.isValid() && screenBounds.topLeft() != bounds.topLeft()) {
                engine.switchScreen();
            }
            screenBounds = bounds;
            engine.pixelRatio = screen->devicePixelRatio();
            engine.configure(bounds.size(), scale, engine.pixelRatio);
        }
        const QPoint local = position - bounds.topLeft();
        const auto prev = engine.state;
        engine.frame(clock.elapsed(), local);
        if (prev != engine.state) {
            qCDebug(animation).noquote() << clock.elapsed() << engine.state;
        }
        cat.present(bounds.topLeft());
        if (showBall) presentBall();
        if (restackPending) restack();
        const int interval = engine.state == "sleep" || engine.state == "sit" ? 40 : 16;
        if (timer.interval() != interval) timer.setInterval(interval);
    }

    void presentBall()
    {
        const bool first = !yarn.isVisible();
        yarn.present(screenBounds.topLeft());
        yarn.setBallInput(engine.ballCenter, engine.ballRadius);
        if (first || front != engine.yarnInFront) {
            front = engine.yarnInFront;
            restackPending = true;
        }
    }

    void restack()
    {
        restackPending = false;
        auto *display = qApp->nativeInterface<QNativeInterface::QX11Application>()->display();
        Window layers[] = {cat.winId(), yarn.internalWinId()};
        if (showBall && front) std::swap(layers[0], layers[1]);
        // XRestackWindows leaves the first window in place and puts the next directly below it.
        XRaiseWindow(display, layers[0]);
        if (showBall) XRestackWindows(display, layers, 2);
    }

    Display *input;
    QSocketNotifier xEvents;
    Sounds sounds;
    Engine engine;
    Sprite cat, yarn;
    QMenu menu;
    QSystemTrayIcon tray;
    QTimer timer;
    QProcess volumeEvents, volumeRead;
    int volume = -1;
    bool volumePending = false;
    QElapsedTimer clock;
    QRect screenBounds;
    double scale = 1.16;
    bool showBall = false;
    bool front = false;
    bool restackPending = true;
};
}

int main(int argc, char **argv)
{
    QApplication app(argc, argv);
    app.setWindowIcon(QIcon(":/upstream/icon.svg"));
    app.setQuitOnLastWindowClosed(false);
    QCommandLineParser parser;
    parser.setApplicationDescription("Cat Cursor · https://cat-cursor-xi.vercel.app/ · Bitan Paul");
    parser.addHelpOption();
    parser.addOptions({{"orange", "Use the orange striped cat."}, {"mute", "Start without sound."},
                       {"no-yarn", "Hide the ball of yarn."}, {"demo", "Show the animation sequence on startup."}});
    parser.process(app);
    auto *x11 = app.nativeInterface<QNativeInterface::QX11Application>();
    Display *qtDisplay = x11 ? x11->display() : nullptr;
    if (!qtDisplay) {
        qCritical("Cat Cursor requires an X11 session.");
        return 1;
    }
    std::unique_ptr<Display, decltype(&XCloseDisplay)> input(
        XOpenDisplay(DisplayString(qtDisplay)), XCloseDisplay);
    if (!input || !selectButtons(input.get())) {
        qCritical("Cannot monitor buttons with XInput 2.");
        return 1;
    }
    try {
        DesktopPet pet(input.get(), parser);
        return app.exec();
    } catch (const std::exception &error) {
        qCritical("%s", error.what());
        return 1;
    }
}
