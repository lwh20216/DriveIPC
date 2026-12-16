#pragma once

#include <QJsonObject>
#include <QWidget>
#include <QPolygonF>
#include <array>

namespace console
{
// The observer has already released its chunks. This widget uses only bounded
// snapshots, never the replay files, the raw sensors or a live IPC handle.
class BevView final : public QWidget
{
  public:
    explicit BevView(QWidget* parent=nullptr);
    void showFrame(const QJsonObject& streams,bool radarOnly,bool tracks);
    bool radarAligned() const { return aligned_; }
    qint64 lastPaintNs() const { return lastPaintNs_; }

  protected:
    void paintEvent(QPaintEvent*) override;

  private:
    std::array<QPolygonF,4> cloud_;
    QPolygonF radar_,history_,centers_;
    bool radarOnly_=false,aligned_=false;
    qint64 lastPaintNs_=0;
};
}
