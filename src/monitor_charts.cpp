#include "monitor_charts.hpp"
#include "console_views.hpp"
#include <QPainter>
#include <QFile>
#include <algorithm>
#include <cmath>

namespace console
{
void UsageBar::paint(QPainter* p,const QStyleOptionViewItem& option,const QModelIndex& index) const
{
    p->save();
    const auto area=option.rect.adjusted(4,4,-4,-4);
    const auto fraction=std::clamp(index.data(Qt::UserRole).toDouble(),0.,1.);
    const auto peak=std::clamp(index.data(Qt::UserRole+1).toDouble(),0.,1.);
    p->fillRect(area,QColor("#26394e"));
    p->fillRect(QRect(area.topLeft(),QSize(qRound(fraction*area.width()),area.height())),
                QColor(fraction>.9 ? "#a84652" : "#116275"));
    if (peak>0)
    {
        p->setPen(QColor("#ffbe68"));
        const int x=area.left()+qRound(peak*(area.width()-1));
        p->drawLine(x,area.top(),x,area.bottom());
    }
    p->setPen(QColor("#f2f7ff"));
    p->drawText(area,Qt::AlignCenter,index.data().toString());
    p->restore();
}

Trends::Trends(QWidget* parent) : QWidget(parent)
{
    setObjectName("resourceTrends");
    setMinimumHeight(106);
    setToolTip("最近 90 个有效样本，各图独立缩放。CPU 为采集进程总计，端到端含融合等待与处理。");
}
void Trends::refresh(const QString& folder,const QList<TraceEvent>& events)
{
    shm_.clear();
    cpu_.clear();
    latency_.clear();
    QFile file(fileIn(folder,"resources.tsv"));
    if (!folder.isEmpty() && file.open(QIODevice::ReadOnly))
    {
        if (file.size()>16384) { file.seek(file.size()-16384); file.readLine(); }
        const auto samples=rows(file.readAll());
        for (const auto& row:samples)
        {
            if (row.size()<4 || row[0]=="monotonic_ns") continue;
            bool valid=false;
            const auto time=row[0].toULongLong(&valid);
            if (!valid) continue;
            const double cpu=row[2].toDouble(&valid);
            if (valid) cpu_<<QPointF(time,cpu);
            const double used=row.value(4).toDouble(&valid);
            if (valid) shm_<<QPointF(time,used/1048576.);
        }
    }
    QHash<QPair<quint64,quint64>,quint64> starts;
    for (const auto& event:events)
        if (event.type=="publish" && event.stream=="lidar")
            starts.insert({event.sequence,event.utc},event.ns);
    for (const auto& event:events)
        if (event.type=="publish" && event.stream=="decision")
        {
            const auto start=starts.value({event.sequence,event.utc});
            if (start && event.ns>=start) latency_<<QPointF(event.ns,(event.ns-start)/1e6);
        }
    for (auto* series:{&cpu_,&shm_,&latency_})
        if (series->size()>90) series->remove(0,series->size()-90);
    update();
}
void Trends::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const auto plot=[&](int i,const QPolygonF& series,QString name,QString unit,QColor color){
        const QRectF area(width()*i/3.+2,0,width()/3.-4,height());
        p.fillRect(area,QColor("#0e1825"));
        p.setPen(QColor("#9cb4cb"));
        p.drawText(area.adjusted(8,5,0,0),Qt::AlignTop|Qt::AlignLeft,name);
        if (series.isEmpty()) { p.drawText(area,Qt::AlignCenter,"暂无历史"); return; }
        p.setPen(color);
        p.drawText(area.adjusted(8,26,0,0),Qt::AlignTop|Qt::AlignLeft,QString::number(series.last().y(),'f',1)+unit);
        const auto limits=series.boundingRect();
        const double base=std::max(0.,limits.top()-.05*limits.bottom());
        QPolygonF line;
        for (auto pt:series)
            line<<QPointF(area.left()+8+(pt.x()-limits.left())/std::max(1.,limits.width())*(area.width()-16),
                         area.bottom()-9-(pt.y()-base)/std::max(.01,limits.bottom()-base)*(area.height()-62));
        p.setPen(QPen(color,1.6));
        p.drawPolyline(line);
        p.setBrush(color);
        p.drawEllipse(line.last(),2,2);
    };
    plot(0,shm_,"/dev/shm"," MiB","#5edbff");
    plot(1,cpu_,"进程 CPU 合计","%","#68e3b2");
    plot(2,latency_,"LiDAR → 模拟规则"," ms","#ffc077");
}

ChunkChart::ChunkChart(const ChunkTrace& sample,QWidget* parent) : QWidget(parent),sample_(sample)
{
    setObjectName("chunkGantt");
    setFixedHeight(126+sample.readers.size()*32);
    setToolTip("横轴为线性时间，零点为 publish 埋点。每条读者色带表示一次 take 至 release 的持有区间。");
}
void ChunkChart::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(),QColor("#0b1624"));
    const auto& pub=sample_.publish;
    const auto first=sample_.loanNs ? sample_.loanNs : pub.ns;
    auto last=std::max(pub.ns,sample_.doneNs);
    for (const auto& r:sample_.readers) last=std::max(last,std::max(r.take.ns,r.releaseNs));
    const double left=160,right=width()-162;
    const auto x=[&](quint64 t) { return left+(right-left)*double(t-first)/std::max<quint64>(1,last-first); };
    const int bottom=height()-28;
    for (int i=0;i<=5;++i)
    {
        const double pos=left+(right-left)*i/5.;
        p.setPen(QColor("#26384e"));
        p.drawLine(QPointF(pos,25),QPointF(pos,bottom));
        p.setPen(QColor("#91aac3"));
        p.drawText(QRectF(pos-50,bottom,100,21),Qt::AlignCenter,
                   QString::number((double(last-first)*i/5.-double(pub.ns-first))/1000.,'f',1));
    }
    p.drawText(12,bottom+16,"距 publish / µs");
    const double zero=x(pub.ns);
    p.setPen(QPen(QColor("#ffbe68"),1.4,Qt::DashLine));
    p.drawLine(QPointF(zero,23),QPointF(zero,bottom));
    p.drawText(QRectF(zero-70,3,140,19),Qt::AlignCenter,"publish  0 µs");
    const auto band=[&](int row,const QString& label,quint64 begin,quint64 end,QColor color) {
        const double y=39+row*32;
        p.setPen(QColor("#c2d4e5"));
        p.drawText(QRectF(12,y-12,left-14,24),Qt::AlignVCenter,label);
        p.setPen(color);
        p.drawText(QRectF(right+12,y-12,138,24),Qt::AlignVCenter|Qt::AlignRight,
                   begin && end ? QString::number((end-begin)/1000.,'f',3)+" µs" : "记录不完整");
        if (!begin) return;
        p.fillRect(QRectF(x(begin),y-6,end ? std::max(1.,x(end)-x(begin)) : 1.,12),color);
        p.drawLine(QPointF(x(begin),y-9),QPointF(x(begin),y+9));
    };
    band(0,"loan → publish",sample_.loanNs,pub.ns,QColor("#5faee3"));
    band(1,"publish 调用",pub.ns,sample_.doneNs,QColor("#ffbe68"));
    int i=2;
    for (const auto& r:sample_.readers)
        band(i++,r.take.node+"  /  "+QString::number(r.take.pid),r.take.ns,r.releaseNs,QColor("#50dabe"));
}
}
