#pragma once
#include "theme.hpp"
#include <QWidget>

namespace console
{
// One raster per view. Exposure and scrolling just blit the current frame.
class Canvas : public QWidget
{
  protected:
    explicit Canvas(QWidget* parent=nullptr) : QWidget(parent)
    {
        setAttribute(Qt::WA_OpaquePaintEvent);
        setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    }
    void invalidate() { dirty_=true; update(); }
    virtual void draw(QPainter& painter)=0;

  private:
    void paintEvent(QPaintEvent*) final
    {
        const auto ratio=devicePixelRatioF();
        if (cache_.size()!=size()*ratio || cache_.devicePixelRatio()!=ratio)
        {
            cache_=QPixmap(size()*ratio);
            cache_.setDevicePixelRatio(ratio);
            dirty_=true;
        }
        if (dirty_)
        {
            cache_.fill(Palette::canvas);
            QPainter painter(&cache_);
            painter.setFont(font());
            draw(painter);
            dirty_=false;
        }
        QPainter(this).drawPixmap(0,0,cache_);
    }
    QPixmap cache_;
    bool dirty_=true;
};
}
