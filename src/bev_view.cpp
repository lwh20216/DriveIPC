#include "bev_view.hpp"
#include "drive/fusion.hpp"
#include <QElapsedTimer>
#include <QJsonArray>
#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>
#include <QDataStream>
#include <algorithm>
#include <cmath>

namespace console
{
namespace
{
bool numeric(const QJsonArray& a,int n)
{
    return a.size()==n && std::all_of(a.begin(),a.end(),[](QJsonValue v){ return v.isDouble(); });
}
QPointF rotate(double x,double y,double angle)
{
    return {x*std::cos(angle)-y*std::sin(angle),x*std::sin(angle)+y*std::cos(angle)};
}

template<class Visit>
void points(const QJsonObject& frame,Visit visit)
{
    if (!frame.contains("points_f32le"))
    {
        for (const auto value:frame["points"].toArray())
        {
            const auto p=value.toArray();
            if (numeric(p,4)) visit(p[0].toDouble(),p[1].toDouble(),p[2].toDouble(),p[3].toDouble());
        }
        return;
    }
    const auto count=frame["point_count"].toInt(-1);
    const auto encoded=frame["points_f32le"].toString();
    if (count<0 || count>4800 || encoded.size()!=4*((16*count+2)/3)) return;
    const auto raw=QByteArray::fromBase64(encoded.toLatin1(),QByteArray::AbortOnBase64DecodingErrors);
    if (raw.isEmpty() || raw.size()!=count*16) return;
    QDataStream data(raw);
    data.setByteOrder(QDataStream::LittleEndian);
    data.setFloatingPointPrecision(QDataStream::SinglePrecision);
    for (int i=0;i<count;++i)
    {
        float p[4];
        data >> p[0] >> p[1] >> p[2] >> p[3];
        if (std::all_of(p,p+4,[](float x){return std::isfinite(x);})) visit(p[0],p[1],p[2],p[3]);
    }
}
}

BevView::BevView(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(220,130);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    setCursor(Qt::OpenHandCursor);
    setToolTip("滚轮定点缩放 · 拖动平移 · 双击复位\n车体 X 向前、Y 向左，原点符号不按车身尺寸绘制\n框为聚类主轴，箭头为跟踪估速 × 1 秒");
}

void BevView::resetView(int range)
{
    if (range>0) range_=range;
    zoom_=1;
    pan_={};
    update();
}

QTransform BevView::projection() const
{
    const double h=std::max(1,height()-36);
    const auto scale=zoom_*(radarOnly_ ? std::min(h,double(width()))/136. : h*.8/range_);
    const QPointF origin=pan_+QPointF(width()*.5,18+h*(radarOnly_ ? .5 : .8));
    return {0,-scale,-scale,0,origin.x(),origin.y()};
}
void BevView::wheelEvent(QWheelEvent* e)
{
    const auto anchor=projection().inverted().map(e->position());
    zoom_=std::clamp(zoom_*std::pow(1.18,e->angleDelta().y()/120.),.35,16.);
    pan_+=e->position()-projection().map(anchor);
    update();
    e->accept();
}
void BevView::mousePressEvent(QMouseEvent* e)
{
    if (e->button()!=Qt::LeftButton) return;
    dragging_=true;
    last_=e->position();
    setCursor(Qt::ClosedHandCursor);
}
void BevView::mouseMoveEvent(QMouseEvent* e)
{
    if (!dragging_) return;
    pan_+=e->position()-last_;
    last_=e->position();
    update();
}
void BevView::mouseReleaseEvent(QMouseEvent* e)
{
    if (e->button()==Qt::LeftButton) { dragging_=false; setCursor(Qt::OpenHandCursor); }
}
void BevView::mouseDoubleClickEvent(QMouseEvent* e)
{
    if (e->button()==Qt::LeftButton) resetView();
}

void BevView::showFrame(const QJsonObject& streams,bool radarOnly)
{
    for (auto& band:elevation_) band.clear();
    for (auto& band:reflectivity_) band.clear();
    radar_.clear();
    history_.clear();
    fov_.clear();
    targets_.clear();
    clusters_.clear();
    radarOnly_=radarOnly;
    const auto cloud=streams["cloud"].toObject(), fused=streams["tracks"].toObject();
    const auto radar=streams["radar_summary"].toObject(),decision=streams["decision"].toObject();
    available_=radarOnly ? !radar.isEmpty() : !cloud.isEmpty();
    const auto ego=fused["ego"].toArray(),sensor=fused["radar_pose"].toArray();
    const auto reference=fused["utc_us"].toInteger();
    const bool same=reference>0 && reference==cloud["utc_us"].toInteger() && fused["seq"].isDouble() && fused["seq"]==cloud["seq"];
    const bool pose=same && fused["pose_valid"].toBool() && numeric(ego,3);
    const auto yaw=pose ? ego[2].toDouble() : 0.;
    aligned_=pose && numeric(sensor,3) && radar["calibrated"].toBool()
        && fused["radar_us"].toInteger()>0 && fused["radar_us"]==radar["utc_us"];
    if (!radarOnly)
    {
        if (cloud["point_format"]=="xyzi")
            points(cloud,[&](double x,double y,double z,double power) {
                elevation_[z<-.25 ? 0 : z<.25 ? 1 : z<.7 ? 2 : z<1.4 ? 3 : z<2.2 ? 4 : 5]<<QPointF(x,y);
                reflectivity_[power<4 ? 0 : power<8 ? 1 : power<16 ? 2 : power<32 ? 3 : power<64 ? 4 : 5]<<QPointF(x,y);
            });
        if (pose)
        {
            for (const auto value:streams["pose"].toObject()["history"].toArray())
            {
                const auto p=value.toArray();
                if (numeric(p,2))
                    history_<<rotate(p[0].toDouble()-ego[0].toDouble(),p[1].toDouble()-ego[1].toDouble(),-yaw);
            }
            const auto f=fused["camera_fov"].toArray();
            if (numeric(f,4) && fused["camera_us"].toInteger()>0 &&
                fused["camera_us"]==streams["vision"].toObject()["utc_us"])
            {
                const QPointF origin(f[0].toDouble(),f[1].toDouble());
                fov_<<origin;
                const double right=f[3].toDouble(),span=std::remainder(f[2].toDouble()-right,2*std::acos(-1.));
                for (int i=0;i<=48;++i) fov_<<origin+rotate(60,0,right+i*span/48);
            }
        }
        const int risk=decision["utc_us"]==fused["utc_us"] && decision["seq"]==fused["seq"]
            && decision["count"].toInt()==2 ? decision["track_id"].toInt() : 0;
        auto boxes=[&](QJsonArray items,bool tracks) {
            for (const auto value:items)
            {
                const auto o=value.toObject();
                if (!o["x"].isDouble() || !o["y"].isDouble() || !o["yaw"].isDouble()) continue;
                const double l=o["l"].toDouble()/2,w=o["w"].toDouble()/2;
                if (l<=0 || w<=0) continue;
                Box b{};
                b.center={o["x"].toDouble(),o["y"].toDouble()};
                for (auto corner:QPolygonF{{l,w},{-l,w},{-l,-w},{l,-w}})
                    b.outline<<b.center+rotate(corner.x(),corner.y(),o["yaw"].toDouble());
                if (!tracks) { clusters_.append(b); continue; }
                const auto id=o["id"].toInt();
                if (id<=0) continue;
                b.flags=o["flags"].toInt();
                b.warning=risk==id;
                b.label=QString("#%1 %2 %3m").arg(id).arg(b.flags&drive::TRACK_CAMERA ? o["class"].toString() : "簇")
                    .arg(std::hypot(b.center.x(),b.center.y()),0,'f',1);
                if (o["vx_mps"].isDouble() && o["vy_mps"].isDouble())
                {
                    b.velocity={o["vx_mps"].toDouble(),o["vy_mps"].toDouble()};
                    b.label+=QString(" %1m/s").arg(std::hypot(b.velocity.x(),b.velocity.y()),0,'f',1);
                }
                targets_.append(b);
            }
        };
        boxes(cloud["obstacles"].toArray(),false);
        if (same) boxes(fused["objects"].toArray(),true);
    }
    if (radar["calibrated"].toBool() && (radarOnly || aligned_))
        points(radar,[&](double x,double y,double,double) {
            if (radarOnly) { radar_<<QPointF(x,y); return; }
            const auto delta=rotate(x,y,sensor[2].toDouble());
            radar_<<rotate(sensor[0].toDouble()-ego[0].toDouble()+delta.x(),
                           sensor[1].toDouble()-ego[1].toDouble()+delta.y(),-yaw);
        });
    update();
}

void BevView::paintEvent(QPaintEvent*)
{
    QElapsedTimer clock;
    clock.start();
    QPainter p(this);
    p.fillRect(rect(),QColor("#09121e"));
    p.setRenderHint(QPainter::Antialiasing);
    if (!available_)
    {
        p.setPen(QColor("#91acc6"));
        p.drawText(rect(),Qt::AlignCenter,radarOnly_ ? "等待雷达强度数据" : "等待点云帧");
        lastPaintNs_=clock.nsecsElapsed();
        return;
    }
    auto font=p.font();
    font.setPixelSize(11);
    p.setFont(font);
    const auto project=projection();
    const auto origin=project.map(QPointF());
    const double scale=-project.m12();
    const QRectF area=QRectF(rect()).adjusted(0,18,0,-18);
    p.save();
    p.setClipRect(area);
    const double step=scale<2 ? 20 : scale<9 ? 10 : scale<23 ? 5 : 1;
    const double grid=step*scale;
    p.setPen(QColor("#192b3e"));
    for (double x=std::fmod(origin.x(),grid);x<width();x+=grid) p.drawLine(QPointF(x,0),QPointF(x,height()));
    for (double y=std::fmod(origin.y(),grid);y<height();y+=grid) p.drawLine(QPointF(0,y),QPointF(width(),y));
    if (layers_[Fov] && !fov_.empty())
    {
        p.setPen(QPen(QColor("#366e86"),1,Qt::DashLine));
        p.setBrush(QColor(43,160,196,22));
        p.drawPolygon(project.map(fov_));
        p.setBrush(Qt::NoBrush);
    }
    const auto rings=radarOnly_ ? QList<int>{10,20,40,60} : QList<int>{10,20,40,60,80,100};
    for (int r:rings)
    {
        p.setPen(QColor("#304458"));
        p.drawEllipse(origin,r*scale,r*scale);
        p.setPen(QColor("#89a5be"));
        p.drawText(origin+QPointF(3,-r*scale+12),QString::number(r)+" m");
    }
    const QColor colors[]{"#5875ac","#528fcf","#2ac4db","#48e4ad","#c6e886","#ffb867"};
    const auto& bands=intensity_ ? reflectivity_ : elevation_;
    if (layers_[Points])
        for (int i=0;i<6;++i)
        {
            p.setPen(QPen(colors[i],std::clamp(scale*.38,1.8,4.),Qt::SolidLine,Qt::RoundCap));
            p.drawPoints(project.map(bands[i]));
        }
    if (layers_[Radar] || radarOnly_)
    {
        p.setPen(QPen(QColor(255,104,131,radarOnly_ ? 235 : 155),radarOnly_ ? 3.6 : 2.4,Qt::SolidLine,Qt::RoundCap));
        p.drawPoints(project.map(radar_));
    }
    if (layers_[History])
    {
        p.setPen(QPen(QColor("#6aeee0"),2.4,Qt::SolidLine,Qt::RoundCap));
        p.drawPolyline(project.map(history_));
    }
    if (layers_[Clusters])
    {
        p.setPen(QPen(QColor("#9caec4"),1,Qt::DashLine));
        for (const auto& b:clusters_) p.drawPolygon(project.map(b.outline));
    }
    QList<QRectF> occupied{QRectF(origin-QPointF(12,14),QSizeF(24,28))};
    if (layers_[Targets])
    {
        for (const auto& b:targets_)
        {
            const bool camera=b.flags&drive::TRACK_CAMERA, radar=b.flags&drive::TRACK_RADAR;
            const QColor color(b.warning ? "#ff785f" : camera ? (radar ? "#55efba" : "#64d9ff") :
                               radar ? "#c0a0ff" : "#879ab2");
            const auto c=project.map(b.center);
            if (b.warning)
            {
                p.setPen(QPen(color,2,Qt::DashLine));
                p.drawLine(origin,c);
            }
            p.setPen(QPen(color,camera || b.warning ? 2.2 : 1.1));
            p.setBrush(QColor(color.red(),color.green(),color.blue(),b.warning ? 105 : 30));
            p.drawPolygon(project.map(b.outline));
            if (!layers_[Velocity]) continue;
            const auto v=project.map(b.center+b.velocity)-c;
            const auto length=std::hypot(v.x(),v.y());
            if (length<4) continue;
            const auto u=v/length;
            const QPointF normal(-u.y(),u.x());
            p.drawLine(c,c+v);
            p.setBrush(color);
            p.drawPolygon(QPolygonF{c+v,c+v-u*5+normal*2.5,c+v-u*5-normal*2.5});
        }
        // Give camera associations and the rule trigger priority over unclassified clusters.
        for (int priority:{2,1,0})
            for (const auto& b:targets_)
            {
                const auto c=project.map(b.center);
                if (!area.contains(c) || priority!=(b.warning ? 2 : (b.flags&drive::TRACK_CAMERA ? 1 : 0))) continue;
                if (!priority && (occupied.size()>=4 || !(b.flags&drive::TRACK_CONFIRMED))) continue;
                const auto label=(b.warning ? "模拟提示 " : "")+b.label;
                const double w=p.fontMetrics().horizontalAdvance(label)+12;
                for (const double dy:{-27.,10.,-48.,31.})
                {
                    QRectF tag(std::clamp(c.x()-w/2,3.,std::max(3.,width()-w-3)),c.y()+dy,w,18);
                    if (!area.contains(tag) || std::any_of(occupied.cbegin(),occupied.cend(),
                        [&](QRectF other){return other.intersects(tag);})) continue;
                    occupied.append(tag);
                    p.setPen(QColor(b.warning ? "#ff9678" : priority ? (b.flags&drive::TRACK_RADAR ? "#55efba" : "#64d9ff") : "#c0cfe0"));
                    p.drawLine(c,QPointF(tag.center().x(),dy<0 ? tag.bottom() : tag.top()));
                    p.setBrush(QColor("#101e30"));
                    p.drawRoundedRect(tag,3,3);
                    p.drawText(tag,Qt::AlignCenter,label);
                    break;
                }
            }
    }
    p.setPen(QPen(QColor("#cefdfb"),1.3));
    p.setBrush(QColor("#0ca49f"));
    p.drawPolygon(QPolygonF{origin+QPointF(0,-11),origin+QPointF(7,-4),origin+QPointF(7,9),
                           origin+QPointF(-7,9),origin+QPointF(-7,-4)});
    p.drawLine(origin+QPointF(-5,0),origin+QPointF(5,0));
    p.restore();
    p.setPen(QColor("#adc4db"));
    p.drawText(9,14,radarOnly_ ? "NAVTECH   /   强度峰" : "BEV     ↑ X 前     ← Y 左");
    p.drawText(rect().adjusted(0,1,-9,0),Qt::AlignRight|Qt::AlignTop,QString("网格 %1 m").arg(step));
    if (radarOnly_)
    {
        if (radar_.empty()) p.drawText(area,Qt::AlignCenter,"无标定或无有效回波");
        p.drawText(9,height()-5,"雷达时刻 · 无径向速度");
    }
    else
    {
        const QStringList levels=intensity_ ? QStringList{"<4","4","8","16","32","≥64"} :
            QStringList{"<−0.25","−0.25","0.25","0.7","1.4","≥2.2 m"};
        int x=9;
        for (int i=0;i<6;++i)
        {
            p.setPen(colors[i]);
            p.drawText(x,height()-5,levels[i]);
            x+=p.fontMetrics().horizontalAdvance(levels[i])+12;
        }
        if (width()>440)
        {
            p.setPen(QColor("#849bb2"));
            p.drawText(rect().adjusted(0,0,-9,-3),Qt::AlignBottom|Qt::AlignRight,"滚轮缩放 · 拖动 · 双击复位");
        }
    }
    p.end();
    lastPaintNs_=clock.nsecsElapsed();
}
}
