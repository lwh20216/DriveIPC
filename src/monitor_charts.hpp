#pragma once

#include "trace_index.hpp"
#include <QStyledItemDelegate>
#include <QWidget>

namespace console
{
class UsageBar final : public QStyledItemDelegate
{
  public:
    using QStyledItemDelegate::QStyledItemDelegate;
    void paint(QPainter*,const QStyleOptionViewItem&,const QModelIndex&) const override;
};
class Trends final : public QWidget
{
  public:
    explicit Trends(QWidget* parent=nullptr);
    void refresh(const QList<QStringList>& samples,const QList<TraceEvent>& events);
  private:
    void paintEvent(QPaintEvent*) override;
    QPolygonF cpu_,shm_,latency_;
};
class ChunkChart final : public QWidget
{
  public:
    explicit ChunkChart(const ChunkTrace& sample,QWidget* parent=nullptr);
  private:
    void paintEvent(QPaintEvent*) override;
    ChunkTrace sample_;
};
}
