#pragma once

#include <QImage>
#include <QJsonObject>
#include "canvas.hpp"

namespace console
{
class VisionView final : public Canvas
{
  public:
    explicit VisionView(QWidget* parent=nullptr);
    void setImage(QImage image) { image_=std::move(image); invalidate(); }
    void showFrame(const QJsonObject& vision,const QJsonObject& tracks);
  protected:
    void draw(QPainter&) override;
  private:
    struct Detection { QRectF box; QString label; bool matched; };
    QImage image_;
    QJsonObject thumbnail_;
    QList<Detection> boxes_;
};
}
