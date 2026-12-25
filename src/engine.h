#pragma once

#include "animation/controller.h"
#include "yarn.h"
#include <QImage>

struct Layer {
    QImage image;
    QPoint origin;
    void begin(QPainter &p, QRectF rect, double ratio);
};

class Engine
{
public:
    Engine() = default;
    Q_DISABLE_COPY_MOVE(Engine)
    void configure(QSizeF size, double scale, double ratio);
    void switchScreen();

    void setOrange(bool value) { orange = value; }

    void setYarn(bool enabled);
    void beginDrag(QPointF point, double ms);
    void button(int code, QPointF point, double ms);
    void frame(double ms, QPointF point);
    void act(Cat::Clip clip);
    void softMeow();
    void startDemo();

    Layer cat, yarn;
    bool yarnInFront = false;
    QPoint ballCenter;
    int ballRadius = 0;
    double pixelRatio = 1;
    QString state;
    std::function<void(const QString &, int)> sound;

private:
    void initialize(QPointF point);
    void play(const QString &name, int loops = 1);
    void soundLoop();
    void onHit(Cat::Clip side, QPointF point);
    QPointF target(QPointF point) const;
    void aim(QPointF point, double ms);
    void grab();
    void release(double ms);
    void bump(double dt);
    void updateYarn(double dt);
    void drawCat();
    void cancelDemo();
    void playWithYarn();
    void demoFrame();
    QSizeF size;
    double scale = 1, lastTime = 0, sleepUntil = 0, lastMeow = -1000;
    bool orange = false, showYarn = false, carryInFront = false;
    QString loop;
    std::optional<Cat::Controller> controller;
    Cat::Frame model;
    Cat::Yarn ball;
    std::optional<QPointF> lastPointer, previousBody;

    struct Ripple {
        QPointF point;
        double at, scale, visibility = 1;
    };

    struct Drag {
        QPointF point;
        double at;
        bool active = false;
    };

    struct Demo {
        double start;
        int index = 0;
        bool solo = false;
        std::optional<double> toyStart;
        QPointF toy;

        explicit Demo(double time)
            : start(time)
        {
        }
    };

    std::deque<Ripple> ripples;
    std::optional<Drag> drag;
    std::optional<Demo> demo;
};
