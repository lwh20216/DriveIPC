#include "route_view.hpp"
#include "console_views.hpp"
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>

namespace console
{
RouteView::RouteView(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(300,260);
    setObjectName("routeGraph");
    setCursor(Qt::PointingHandCursor);
    setToolTip("点击节点追踪上下游，点击空白恢复全图。蓝色为发布或取样，绿色为段号、偏移、长度及 CRC 匹配的多读者记录。");
}

void RouteView::setRoutes(const QMap<QString,Route>& routes,const QString& focus)
{
    routes_=routes;
    focus_=focus;
    update();
}
void RouteView::mousePressEvent(QMouseEvent* e)
{
    if (!selected || e->button()!=Qt::LeftButton) return;
    for (auto it=bounds_.cbegin();it!=bounds_.cend();++it)
        if (it->contains(e->position()))
        {
            const QString key=it.key();
            selected(key==focus_ ? QString{} : key);
            return;
        }
    selected({});
}

void RouteView::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(),QColor("#0b1523"));
    bounds_.clear();
    if (routes_.isEmpty())
    {
        p.setPen(QColor("#93aac1"));
        p.drawText(rect(),Qt::AlignCenter,"等待 RouDi 端口快照");
        return;
    }
    // Names prefixed by @ denote topics. A runtime and a topic may share a name.
    struct Edge { QString from,to; int state; };
    QList<Edge> edges;
    QSet<QString> nodes;
    for (auto it=routes_.cbegin();it!=routes_.cend();++it)
    {
        const auto topic="@"+it.key();
        nodes.insert(topic);
        for (const auto& name:it->pubs)
        {
            nodes.insert(name);
            edges.append({name,topic,it->packets ? 1 : 0});
        }
        for (const auto& name:it->subs)
        {
            nodes.insert(name);
            edges.append({topic,name,it->matched.contains(name) ? 2 : it->observed.contains(name) ? 1 : 0});
        }
    }
    const bool replay=nodes.contains("@lidar") || nodes.contains("@camera") || nodes.contains("@tracks");
    const bool compact=width()<420;
    const double margin=compact ? 12. : 20.;
    const auto place=[&](const QStringList& keys,double y) {
        const double pitch=(width()-2*margin)/std::max<qsizetype>(1,keys.size());
        for (int i=0;i<keys.size();++i)
        {
            const auto& k=keys[i];
            if (!nodes.contains(k)) continue;
            const double h=k.startsWith('@') ? 36 : 23;
            const double w=std::min(134.,std::max(54.,pitch-(compact ? 6. : 10.)));
            bounds_[k]=QRectF(margin+(i+.5)*pitch-w/2,height()*y-h/2,w,h);
        }
    };
    if (replay)
    {
        place({"pub-camera","pub-lidar","pub-radar","pub-state"},.055);
        place({"@camera","@lidar","@radar","@state"},.202);
        place({"vision","cloud","radar","vehicle"},.35);
        place({"@vision","@cloud","@radar_summary","@pose"},.498);
        place({"fusion"},.655);
        place({"@tracks","planning","@decision"},.802);
        place({"scene","monitor","record"},.945);
    }
    else
    {
        QStringList pubs,topics,subs;
        for (auto it=routes_.cbegin();it!=routes_.cend();++it)
        {
            pubs+=it->pubs;
            topics+="@"+it.key();
            subs+=it->subs;
        }
        pubs.removeDuplicates();
        subs.removeDuplicates();
        place(pubs,.2);
        place(topics,.5);
        place(subs,.8);
    }
    QSet<QString> highlighted;
    if (nodes.contains(focus_))
        for (bool upstream:{true,false})
        {
            QSet<QString> found{focus_};
            qsizetype before;
            do
            {
                before=found.size();
                for (const auto& edge:edges)
                    if (found.contains(upstream ? edge.to : edge.from)) found.insert(upstream ? edge.from : edge.to);
            } while (before!=found.size());
            highlighted.unite(found);
        }
    // Shared branch paths are drawn dim first, so the selected path stays visible.
    const auto litEdge=[&](const Edge& edge) {
        return highlighted.isEmpty() || (highlighted.contains(edge.from) && highlighted.contains(edge.to));
    };
    std::stable_sort(edges.begin(),edges.end(),[&](const Edge& a,const Edge& b){return litEdge(a)<litEdge(b);});
    for (const auto& edge:edges)
    {
        if (!bounds_.contains(edge.from) || !bounds_.contains(edge.to)) continue;
        const auto a=bounds_.value(edge.from),b=bounds_.value(edge.to);
        const bool lit=litEdge(edge);
        QColor color(edge.state==2 ? "#43d9ab" : edge.state==1 ? "#51bdea" : "#627991");
        if (!lit) color.setAlpha(48);
        p.setPen(QPen(color,lit ? 1.35 : .8,edge.state ? Qt::SolidLine : Qt::DashLine));
        QPointF from(a.center().x(),a.bottom()),to(b.center().x(),b.top());
        QPainterPath line(from);
        const bool horizontal=std::abs(a.center().y()-b.center().y())<1;
        if (horizontal)
        {
            from={a.right(),a.center().y()};
            to={b.left(),b.center().y()};
            line.moveTo(from);
        }
        else if (replay && b.top()-a.bottom()>height()*.23)
        {
            // Route monitor/record and scene fan-out outside the four processing lanes.
            const double bus=edge.to=="scene" ? std::max(5.,margin*0.5)
                : width()-(edge.to=="record" ? std::max(5.,margin*0.45) : std::max(10.,margin*0.9));
            const double y=a.bottom()+(edge.to=="record" ? 8 : 4);
            to.setX(b.center().x()+(edge.to=="scene" ? -22. : 22.));
            line.lineTo(from.x(),y);
            line.lineTo(bus,y);
            line.lineTo(bus,b.top()-6);
            line.lineTo(to.x(),b.top()-6);
        }
        else
        {
            const double mid=(from.y()+to.y())/2;
            line.cubicTo(from.x(),mid,to.x(),mid,to.x(),to.y());
        }
        line.lineTo(to);
        p.drawPath(line);
        p.drawLine(to,to+(horizontal ? QPointF(-4,-2) : QPointF(-2,-4)));
        p.drawLine(to,to+(horizontal ? QPointF(-4,2) : QPointF(2,-4)));
    }
    auto font=p.font();
    font.setPixelSize(compact ? 11 : 12);
    p.setFont(font);
    for (auto it=bounds_.cbegin();it!=bounds_.cend();++it)
    {
        const bool topic=it.key().startsWith('@'),chosen=focus_==it.key();
        const auto box=it.value();
        const int maxText=std::max(16,int(box.width())-6);
        p.setOpacity(highlighted.isEmpty() || highlighted.contains(it.key()) ? 1. : .49);
        p.setPen(QPen(QColor(chosen ? "#ffc273" : topic ? "#27738d" : "#364c66"),chosen ? 2 : 1));
        p.setBrush(QColor(chosen ? "#3c3329" : topic ? "#103346" : "#1c2a3d"));
        p.drawRoundedRect(box,5,5);
        p.setPen(QColor(chosen ? "#ffcc87" : topic ? "#96e6fb" : "#dbe7f4"));
        if (!topic)
        {
            p.drawText(box,Qt::AlignCenter,p.fontMetrics().elidedText(it.key(),Qt::ElideRight,maxText));
            continue;
        }
        const auto key=it.key().mid(1);
        const auto route=routes_.constFind(key);
        p.drawText(box.adjusted(0,0,0,-15),Qt::AlignCenter,
            p.fontMetrics().elidedText(topicName(key),Qt::ElideRight,maxText));
        auto small=font;
        small.setPixelSize(compact ? 9 : 10);
        p.setFont(small);
        p.setPen(QColor("#a7c7df"));
        const auto rate=route->packets ? QString("%1 Hz · %2/s").arg(route->packets).arg(byteSize(route->bytes)) : "—";
        p.drawText(box.adjusted(0,16,0,0),Qt::AlignCenter,
            p.fontMetrics().elidedText(rate,Qt::ElideRight,maxText));
        p.setFont(font);
    }
}
}
