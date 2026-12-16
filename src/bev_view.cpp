#include "bev_view.hpp"
#include <QElapsedTimer>
#include <QJsonArray>
#include <QPainter>
#include <algorithm>
#include <cmath>

namespace console
{
namespace
{
bool position(const QJsonArray& point)
{
    return point.size()>=2 && point[0].isDouble() && point[1].isDouble();
}

QPointF rotate(double x,double y,double angle)
{
    return {x*std::cos(angle)-y*std::sin(angle),x*std::sin(angle)+y*std::cos(angle)};
}
}

BevView::BevView(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(225,190);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    setToolTip("车体坐标系 · X 向前，Y 向左 · 网格间隔 10 m\n雷达峰为强度观测，不表示车辆或速度");
}

void BevView::showFrame(const QJsonObject& streams,bool radarOnly,bool tracks)
{
    for (auto& band:cloud_) band.clear();
    radar_.clear();
    history_.clear();
    centers_.clear();
    radarOnly_=radarOnly;
    const auto cloud=streams["cloud"].toObject(), fused=streams["tracks"].toObject();
    const auto radar=streams["radar_summary"].toObject();
    const auto ego=fused["ego"].toArray(),sensor=fused["radar_pose"].toArray();
    const auto reference=fused["utc_us"].toInteger();
    const bool same=reference>0 && reference==cloud["utc_us"].toInteger() && fused["seq"]==cloud["seq"];
    const bool pose=same && fused["pose_valid"].toBool() && position(ego) && ego.size()==3 && ego[2].isDouble();
    const auto yaw=pose ? ego[2].toDouble() : 0.;
    // The radar peaks are in the ego frame at radar time. Use both interpolated
    // poses to compensate ego motion, exactly as for fusion associations.
    aligned_=pose && position(sensor) && sensor.size()==3 && sensor[2].isDouble()
        && radar["calibrated"].toBool() && fused["radar_us"].toInteger()>0
        && fused["radar_us"]==radar["utc_us"];
    if (!radarOnly)
    {
        // Older archives have one-metre grid cells, not individual returns.
        if (cloud["point_format"]=="xyzi")
            for (const auto value:cloud["points"].toArray())
            {
                const auto p=value.toArray();
                if (!position(p) || p.size()!=4 || !p[2].isDouble()) continue;
                const double z=p[2].toDouble();
                cloud_[z<.25 ? 0 : z<1 ? 1 : z<2 ? 2 : 3].append({p[0].toDouble(),p[1].toDouble()});
            }
        if (pose)
            for (const auto value:streams["pose"].toObject()["history"].toArray())
            {
                const auto p=value.toArray();
                if (position(p))
                    history_<<rotate(p[0].toDouble()-ego[0].toDouble(),p[1].toDouble()-ego[1].toDouble(),-yaw);
            }
        if (same && tracks)
            for (const auto value:fused["objects"].toArray())
            {
                const auto object=value.toObject();
                if (object["x"].isDouble() && object["y"].isDouble() && object["hits"].toInt()>=3)
                    centers_<<QPointF(object["x"].toDouble(),object["y"].toDouble());
            }
    }
    if (radar["calibrated"].toBool() && (radarOnly || aligned_))
        for (const auto value:radar["points"].toArray())
        {
            const auto p=value.toArray();
            if (!position(p)) continue;
            QPointF pt(p[0].toDouble(),p[1].toDouble());
            if (!radarOnly)
            {
                const auto delta=rotate(pt.x(),pt.y(),sensor[2].toDouble());
                pt=rotate(sensor[0].toDouble()-ego[0].toDouble()+delta.x(),
                          sensor[1].toDouble()-ego[1].toDouble()+delta.y(),-yaw);
            }
            radar_<<pt;
        }
    update();
}

void BevView::paintEvent(QPaintEvent*)
{
    QElapsedTimer clock;
    clock.start();
    QPainter p(this);
    p.fillRect(rect(),QColor("#0b1a29"));
    p.setRenderHint(QPainter::Antialiasing);
    const auto area=QRectF(rect()).adjusted(12,23,-12,-23);
    const double scale=std::min(area.height()/(radarOnly_ ? 136. : 80.),area.width()/(radarOnly_ ? 136. : 60.));
    const QPointF origin(area.center().x(),area.center().y()+(radarOnly_ ? 0. : 28.*scale));
    const QTransform project(0,-scale,-scale,0,origin.x(),origin.y());
    p.save();
    p.setClipRect(area);
    for (int i=-60;i<=60;i+=10)
    {
        p.setPen(QPen(QColor(i ? "#1d3448" : "#45637b"),1));
        p.drawLine(project.map(QPointF(i,-75)),project.map(QPointF(i,75)));
        p.drawLine(project.map(QPointF(-75,i)),project.map(QPointF(75,i)));
        if (i%20==0)
        {
            p.setPen(QColor("#92afbf"));
            p.drawText(QPointF(13,origin.y()-i*scale-3),QString::number(i)+" m");
        }
    }
    const std::array<QColor,4> colors{QColor("#447fb5"),QColor("#36cbb5"),QColor("#b1db83"),QColor("#ffbf69")};
    for (size_t i=0;i<cloud_.size();++i)
    {
        p.setPen(QPen(colors[i],std::clamp(scale*.28,1.65,3.),Qt::SolidLine,Qt::RoundCap));
        p.drawPoints(project.map(cloud_[i]));
    }
    p.setPen(QPen(QColor("#ff7588"),radarOnly_ ? 3.5 : 2.8,Qt::SolidLine,Qt::RoundCap));
    p.drawPoints(project.map(radar_));
    p.setPen(QPen(QColor("#f8fafc"),1.5));
    for (const auto& center:centers_) p.drawEllipse(project.map(center),4,4);
    p.setPen(QPen(QColor("#65edf7"),2.7,Qt::SolidLine,Qt::RoundCap));
    p.drawPolyline(project.map(history_));
    p.setBrush(QColor("#eef8ff"));
    p.setPen(QPen(QColor("#0a2037"),1.1));
    p.drawPolygon(QPolygonF{origin+QPointF(0,-9),origin+QPointF(6,7),origin+QPointF(0,4),origin+QPointF(-6,7)});
    p.restore();
    p.setPen(QColor("#c5dae7"));
    p.drawText(QRectF(11,1,width()-20,21),Qt::AlignVCenter,radarOnly_ ? "雷达时刻 · 强度峰" : "车体坐标   ↑ 前   ← 左");
    if (width()>=275)
        p.drawText(QRectF(0,1,width()-12,21),Qt::AlignRight|Qt::AlignVCenter,"网格 10 m");
    if (radarOnly_ && radar_.empty())
        p.drawText(area.adjusted(0,-64,0,0),Qt::AlignCenter,"无标定或无有效回波");
    if (!radarOnly_)
    {
        int x=11;
        const QStringList labels{"<0.25","0.25–1","1–2","≥2 m"};
        for (int i=0;i<4;++i)
        {
            p.setPen(colors[i]);
            p.drawText(x,height()-7,labels[i]);
            x+=p.fontMetrics().horizontalAdvance(labels[i])+12;
        }
    }
    else p.drawText(11,height()-7,"Navtech · 无径向速度");
    p.end();
    lastPaintNs_=clock.nsecsElapsed();
}
}
