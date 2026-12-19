#pragma once

#include <QImage>
#include <QJsonObject>
#include <QWidget>

namespace console
{
class VisionView final : public QWidget
{
  public:
    explicit VisionView(QWidget* parent=nullptr);
    void showFrame(const QJsonObject& vision,const QJsonObject& tracks);
  protected:
    void paintEvent(QPaintEvent*) override;
  private:
    struct Detection { QRectF box; QString label; bool matched; };
    QImage image_;
    QList<Detection> boxes_;
};
}
