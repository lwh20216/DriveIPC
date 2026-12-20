#include "vision_view.hpp"
#include <QBuffer>
#include <QImageReader>
#include <QJsonArray>
#include <QPainterPath>
#include <cmath>

namespace console
{
namespace
{
QImage decode(const QJsonObject& thumb)
{
    const int w=thumb["w"].toInt(),h=thumb["h"].toInt();
    if (w<1 || h<1 || w>600 || h>600) return {};
    if (thumb.contains("jpeg_b64"))
    {
        const auto encoded=thumb["jpeg_b64"].toString();
        if (encoded.size()>164000) return {};
        auto data=QByteArray::fromBase64(encoded.toLatin1(),QByteArray::AbortOnBase64DecodingErrors);
        QBuffer buffer(&data);
        buffer.open(QIODevice::ReadOnly);
        QImageReader reader(&buffer,"JPEG");
        if (reader.size()==QSize(w,h)) return reader.read();
        return {};
    }
    const auto legacy=thumb["gray_hex"].toString();
    if (legacy.size()!=2*w*h) return {};
    const auto gray=QByteArray::fromHex(legacy.toLatin1());
    if (gray.size()!=w*h) return {};
    return QImage(reinterpret_cast<const uchar*>(gray.constData()),w,h,w,QImage::Format_Grayscale8).copy();
}
}

VisionView::VisionView(QWidget* parent) : Canvas(parent)
{
    setObjectName("visionCanvas");
    setMinimumSize(145,105);
}
void VisionView::showFrame(const QJsonObject& vision,const QJsonObject& tracks)
{
    const auto thumb=vision["thumbnail"].toObject();
    if (thumb!=thumbnail_) image_=decode(thumb);
    thumbnail_=thumb;
    boxes_.clear();
    setToolTip({});
    invalidate();
    const double w=vision["image_w"].toDouble(),h=vision["image_h"].toDouble();
    if (image_.isNull() || w<=0 || h<=0) return;
    QMap<int,QString> distances;
    if (tracks["camera_us"].toInteger()>0 && tracks["camera_us"]==vision["utc_us"])
        for (const auto item:tracks["objects"].toArray())
        {
            const auto o=item.toObject();
            const auto index=o["detection_index"].toInt(-1);
            if (index>=0 && o["x"].isDouble() && o["y"].isDouble())
                distances[index]=QString("  #%1 %2m").arg(o["id"].toInt())
                    .arg(std::hypot(o["x"].toDouble(),o["y"].toDouble()),0,'f',1);
        }
    const auto detections=vision["detections"].toArray();
    QStringList labels;
    for (int i=0;i<detections.size();++i)
    {
        const auto d=detections[i].toObject();
        QRectF box(QPointF(d["left"].toDouble()/w,d["top"].toDouble()/h),
                   QPointF(d["right"].toDouble()/w,d["bottom"].toDouble()/h));
        if (!box.isValid() || !d["score"].isDouble()) continue;
        const auto label=d["class"].toString().replace('_',' ')+QString(" %1%").arg(qRound(100*d["score"].toDouble()))+distances.value(i);
        boxes_.append({box,label,distances.contains(i)});
        labels<<label;
    }
    setToolTip(labels.join('\n'));
}
void VisionView::draw(QPainter& p)
{
    p.setRenderHints(QPainter::Antialiasing);
    if (image_.isNull())
    {
        p.setPen(Palette::muted);
        p.drawText(rect(),Qt::AlignCenter,"等待数据");
        return;
    }
    QRectF frame(QPointF(),image_.size().scaled(size(),Qt::KeepAspectRatio));
    frame.moveCenter(QRectF(rect()).center());
    QPainterPath path;
    path.addRoundedRect(frame.adjusted(.5,.5,-.5,-.5),7,7);
    p.setClipPath(path);
    p.setRenderHint(QPainter::SmoothPixmapTransform,frame.width()<image_.width());
    p.drawImage(frame,image_);
    p.setClipping(false);
    p.setPen(Palette::line);
    p.drawPath(path);
    if (boxes_.isEmpty()) return;
    auto font=p.font();
    font.setPixelSize(width()>450 ? 13 : 11);
    font.setWeight(QFont::DemiBold);
    p.setFont(font);
    QList<QRectF> used;
    for (const auto& d:boxes_)
    {
        const auto& b=d.box;
        QRectF box(frame.left()+b.x()*frame.width(),frame.top()+b.y()*frame.height(),
                   b.width()*frame.width(),b.height()*frame.height());
        const QColor color(d.matched ? Palette::track : Palette::camera);
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(Palette::paper,3.4));
        p.drawRect(box);
        p.setPen(QPen(color,1.7));
        p.drawRect(box);
        const int w=p.fontMetrics().horizontalAdvance(d.label)+10;
        const double x=std::clamp(box.left(),1.,double(std::max(1,width()-w-1)));
        for (int j=0;j<height()/18;++j)
        {
            const double y=j%2 ? box.bottom()+1+18*(j/2) : box.top()-18-18*(j/2);
            QRectF tag(x,y,w,17);
            if (!QRectF(rect()).contains(tag) ||
                std::any_of(used.cbegin(),used.cend(),[&](QRectF r){return tag.intersects(r);})) continue;
            used.append(tag);
            p.setPen(QPen(color,1));
            if (j>0 || x!=box.left())
                p.drawLine(j%2 ? box.bottomLeft() : box.topLeft(),j%2 ? tag.topLeft() : tag.bottomLeft());
            p.fillRect(tag,Palette::paper);
            p.setPen(color);
            p.drawText(tag,Qt::AlignCenter,d.label);
            break;
        }
    }
}
}
