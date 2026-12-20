#pragma once

#include <QJsonObject>
#include "canvas.hpp"
#include <QPolygonF>
#include <array>

namespace console
{
// Only bounded, already released observations enter this widget.
class BevView final : public Canvas
{
  public:
    enum Layer { Points, Clusters, Targets, Velocity, Radar, History, Fov, LayerCount };
    explicit BevView(QWidget* parent=nullptr);
    void showFrame(const QJsonObject& streams,bool radarOnly=false);
    void setLayer(Layer layer,bool visible) { layers_[layer]=visible; invalidate(); }
    void setIntensity(bool enabled) { intensity_=enabled; invalidate(); }
    void resetView(int range=0);
    bool radarAligned() const { return aligned_; }
    bool hasFov() const { return !fov_.isEmpty(); }
    qint64 lastPaintNs() const { return lastPaintNs_; }
    QTransform projection() const;

  protected:
    void draw(QPainter&) override;
    void wheelEvent(QWheelEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;

  private:
    struct Box {
        QPolygonF outline;
        QPointF center,velocity;
        int flags;
        QString label;
        bool warning;
    };
    std::array<bool,LayerCount> layers_{{true,false,true,true,true,true,true}};
    std::array<QPolygonF,6> elevation_,reflectivity_;
    QList<Box> clusters_,targets_;
    QPolygonF radar_,history_,fov_;
    bool available_=false,radarOnly_=false,aligned_=false,intensity_=false,dragging_=false;
    int range_=60;
    double zoom_=1;
    QPointF pan_,last_;
    qint64 lastPaintNs_=0;
};
}
