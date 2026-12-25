#pragma once
#include "rig.h"
#include <QPainter>

namespace Cat {
inline QPen roundPen(QColor color, double width)
{
    return QPen(color, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
}

void drawEffects(QPainter &p, const Rig &rig, bool front, QRectF view);
void paintCat(QPainter &p, const Pose &pose, QPointF origin, double scale, bool orange, QRectF viewport);
} // namespace Cat
