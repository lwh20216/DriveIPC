#pragma once

#include <QElapsedTimer>
#include <QString>
#include <QTimer>
#include <QVector3D>
#include <QWidget>
#include <vector>

namespace console
{
enum class SrShape { Obstacle, Car, Truck, Pedestrian, Cycle };

struct SrObject
{
    QString track;
    QVector3D ground;
    float length, width, height, yaw;
    SrShape shape;
    bool warning = false;
    QString caption;
};

struct SrSample
{
    QVector3D position;
    float value;
};

struct SrFrame
{
    std::vector<SrSample> lidar, radar;
    std::vector<SrObject> objects;
    bool doppler=false, live=false, hasData=false, heightGrid=false;
    float speed=-1, nearest=-1;
    int decision=-1;
    int clusters=0, references=0;
};

class SrView final : public QWidget
{
  public:
    explicit SrView(QWidget* parent=nullptr);
    void showFrame(SrFrame frame);

  protected:
    void paintEvent(QPaintEvent*) override;
    void wheelEvent(QWheelEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;

  private:
    SrFrame frame_;
    std::vector<SrObject> previous_;
    QTimer animate_;
    QElapsedTimer elapsed_;
    QPointF dragStart_;
    double yaw_=0, zoom_=1, raise_=0;
};
} // namespace console
