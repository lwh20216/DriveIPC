#include "sr_view.hpp"
#include "drive/scene.hpp"

#include <QFont>
#include <QHash>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <algorithm>
#include <array>
#include <cmath>

namespace console
{
namespace
{
constexpr float TAU=6.28318530718f;

class Camera
{
  public:
    Camera(const QRectF& viewport,double yaw,double zoom,double elevation)
    {
        const auto d=12.8/zoom;
        eye_=QVector3D(-d*std::cos(yaw),d*std::sin(yaw),(7.4+elevation)/zoom);
        const auto target=QVector3D(13,0,0.65);
        forward_=(target-eye_).normalized();
        right_=QVector3D::crossProduct(forward_,QVector3D(0,0,1)).normalized();
        up_=QVector3D::crossProduct(right_,forward_);
        center_={viewport.center().x(),viewport.top()+viewport.height()*0.49};
        lens_=viewport.height()*0.92;
    }
    double depth(const QVector3D& point) const
    {
        return QVector3D::dotProduct(point-eye_,forward_);
    }
    QPointF project(const QVector3D& point) const
    {
        const auto relative=point-eye_;
        const auto scale=lens_/std::max(0.7,depth(point));
        return center_+QPointF(QVector3D::dotProduct(relative,right_)*scale,-QVector3D::dotProduct(relative,up_)*scale);
    }
    double scaleAt(const QVector3D& point) const { return lens_/std::max(0.7,depth(point)); }
    double horizon() const { return project(QVector3D(10000,0,0)).y(); }
  private:
    QVector3D eye_, forward_, right_, up_;
    QPointF center_;
    double lens_;
};

QVector3D modelPoint(const SrObject& model,float x,float y,float z)
{
    const auto c=std::cos(model.yaw),s=std::sin(model.yaw);
    return model.ground+QVector3D(c*x-s*y,s*x+c*y,z);
}

QColor shaded(QColor base,double factor)
{
    base.setRedF(std::clamp(base.redF()*factor,0.0,1.0));
    base.setGreenF(std::clamp(base.greenF()*factor,0.0,1.0));
    base.setBlueF(std::clamp(base.blueF()*factor,0.0,1.0));
    return base;
}

struct Face
{
    QPolygonF outline;
    QColor fill, edge;
    double depth;
};

class Mesh
{
  public:
    explicit Mesh(const Camera& camera) : camera_(camera) {}
    void body(const SrObject& model,float x,float length,float width,float z,float height,
              QColor base,QColor outline,float taper=0.88f)
    {
        const auto ring=std::array<QPointF,8>{{{-.5,-.36},{-.41,-.5},{.38,-.5},{.5,-.34},
                                              {.5,.34},{.38,.5},{-.41,.5},{-.5,.36}}};
        std::array<QVector3D,8> bottom,top;
        for (size_t i=0;i<ring.size();++i)
        {
            bottom[i]=modelPoint(model,x+ring[i].x()*length,ring[i].y()*width,z);
            top[i]=modelPoint(model,x+ring[i].x()*length*taper,ring[i].y()*width*taper,z+height);
        }
        add(top,shaded(base,1.16),outline);
        for (size_t i=0;i<ring.size();++i)
        {
            const auto j=(i+1)%ring.size();
            const auto shade=(i==0 || i==1 || i==7) ? 0.73 : i==3 ? 0.87 : 0.95;
            add(std::array<QVector3D,4>{bottom[i],bottom[j],top[j],top[i]},shaded(base,shade),outline);
        }
    }
    void vehicle(const SrObject& m,bool own=false)
    {
        const auto l=m.length,w=m.width,h=m.height;
        const QColor base=own ? QColor("#188799") : QColor("#7d95ab");
        const QColor edge=m.warning ? QColor("#ffb574") : own ? QColor("#8cf5f5") : QColor("#b4c9d8");
        const QColor dark("#172d42");
        const float clearance=std::min(0.30f,h*.20f);
        const float wheels=m.shape==SrShape::Truck ? .31f : .22f;
        for (const float end : {-.32f,.32f})
            for (const float side : {-1.f,1.f})
            {
                auto tire=m;
                tire.ground=modelPoint(m,end*l,side*.44f*w,0);
                body(tire,0,wheels*2,.16f*w,0,clearance*1.6f,QColor("#0c1724"),QColor("#3c5368"));
            }
        if (m.shape==SrShape::Truck)
        {
            body(m,-l*.09f,l*.80f,w,clearance,h*.42f,base,edge);
            body(m,-l*.14f,l*.64f,w*.94f,clearance+h*.36f,h*.45f,shaded(base,1.04),edge);
            body(m,l*.32f,l*.32f,w*.95f,clearance,h*.78f,base,edge);
            body(m,l*.36f,l*.20f,w*.91f,clearance+h*.41f,h*.27f,dark,QColor("#618398"));
        }
        else
        {
            body(m,0,l,w,clearance,h*.43f,base,edge);
            body(m,-l*.025f,l*.62f,w*.88f,clearance+h*.34f,h*.43f,dark,QColor("#7194a9"),.72f);
            body(m,-l*.040f,l*.43f,w*.68f,clearance+h*.70f,h*.11f,shaded(base,1.10),edge);
        }
        for (const float sign : {-1.f,1.f})
        {
            auto light=m;
            light.ground=modelPoint(m,-l*.497f,sign*w*.31f,clearance+h*.24f);
            body(light,0,.15f,w*.17f,0,std::min(.13f,h*.1f),QColor(own ? "#85f5f4" : "#ed8977"),Qt::transparent);
        }
    }
    void target(const SrObject& m)
    {
        if (m.shape==SrShape::Car || m.shape==SrShape::Truck)
        {
            vehicle(m);
            return;
        }
        if (m.shape==SrShape::Obstacle)
        {
            body(m,0,m.length,m.width,0,m.height,m.warning ? QColor(249,121,52,75) : QColor(54,157,180,48),
                 m.warning ? QColor("#ffb574") : QColor(101,218,229,170),1);
            return;
        }
        if (m.shape==SrShape::Cycle)
        {
            body(m,0,m.length,m.width*.52f,0,m.height*.42f,QColor("#aa8f63"),QColor("#edd9a9"));
            body(m,-m.length*.07f,m.length*.34f,m.width*.48f,m.height*.36f,m.height*.35f,
                 QColor("#b3a47b"),QColor("#f0daad"));
        }
        else
        {
            body(m,0,m.length*.52f,m.width*.80f,0,m.height*.43f,QColor("#607e94"),QColor("#a9c4d7"));
            body(m,0,m.length*.73f,m.width,m.height*.39f,m.height*.43f,QColor("#c3b2a0"),QColor("#e6d0b9"));
        }
        body(m,0,std::max(.15f,m.width*.48f),std::max(.12f,m.width*.48f),m.height*.76f,m.height*.24f,
             QColor("#dfc2a7"),QColor("#ffe3c6"));
    }
    void paint(QPainter& painter)
    {
        std::stable_sort(faces_.begin(),faces_.end(),[](const Face& a,const Face& b){ return a.depth>b.depth; });
        for (const auto& face : faces_)
        {
            painter.setPen(face.edge.alpha() ? QPen(face.edge,0.7) : Qt::NoPen);
            painter.setBrush(face.fill);
            painter.drawPolygon(face.outline);
        }
    }
  private:
    template<size_t N>
    void add(const std::array<QVector3D,N>& vertices,QColor fill,QColor edge)
    {
        QPolygonF polygon;
        double sum=0;
        for (const auto& vertex : vertices)
        {
            const auto depth=camera_.depth(vertex);
            if (depth<.7) return;
            sum+=depth;
            polygon<<camera_.project(vertex);
        }
        faces_.push_back({std::move(polygon),fill,edge,sum/N});
    }
    const Camera& camera_;
    std::vector<Face> faces_;
};

void line(QPainter& p,const Camera& camera,const QVector3D& a,const QVector3D& b)
{
    if (camera.depth(a)>.7 && camera.depth(b)>.7) p.drawLine(camera.project(a),camera.project(b));
}

void floor(QPainter& p,const Camera& camera,const QRectF& rect,bool active,bool hazard,float nearest)
{
    const auto horizon=camera.horizon();
    QLinearGradient backdrop(rect.left(),rect.top(),rect.left(),rect.bottom());
    backdrop.setColorAt(0,QColor("#101d2e"));
    backdrop.setColorAt(.37,QColor("#18344b"));
    backdrop.setColorAt(.70,QColor("#101f30"));
    backdrop.setColorAt(1,QColor("#08121e"));
    p.fillRect(rect,backdrop);
    QLinearGradient glow(0,horizon-44,0,horizon+65);
    glow.setColorAt(0,QColor(36,131,157,0));
    glow.setColorAt(.43,QColor(40,126,160,65));
    glow.setColorAt(1,QColor(28,84,125,0));
    p.fillRect(QRectF(rect.left(),horizon-44,rect.width(),109),glow);

    for (int x=-5;x<=80;x+=5)
    {
        p.setPen(QPen(x%10==0 ? QColor(84,130,156,98) : QColor(73,111,145,57),1));
        line(p,camera,QVector3D(x,-26,0),QVector3D(x,26,0));
    }
    p.setPen(QPen(QColor(73,111,145,69),1));
    for (int y=-24;y<=24;y+=3)
        line(p,camera,QVector3D(-5,y,0),QVector3D(80,y,0));
    if (!active) return;
    QPolygonF zone;
    const float width=drive::FRONT_HALF_WIDTH_M;
    const float near=drive::FRONT_START_M,far=drive::FRONT_LIMIT_M;
    for (const auto& v : {QVector3D(near,width,.015),QVector3D(far,width,.015),
                          QVector3D(far,-width,.015),QVector3D(near,-width,.015)})
        zone<<camera.project(v);
    p.setPen(QPen(hazard ? QColor(247,176,115,170) : QColor(93,228,222,142),1.1,Qt::DashLine));
    p.setBrush(hazard ? QColor(246,158,102,29) : QColor(63,211,213,24));
    p.drawPolygon(zone);
    if (hazard && nearest>=near && nearest<=far)
    {
        p.setPen(QPen(QColor("#f2ac72"),2));
        line(p,camera,{nearest,-width,.04f},{nearest,width,.04f});
    }
    p.setFont(QFont(p.font().family(),8));
    p.setPen(QColor("#7d9fb8"));
    for (int m=10;m<=50;m+=10)
    {
        const auto point=camera.project({float(m),-3.0f,0.0f});
        p.drawText(point+QPointF(2,-1),QString::number(m)+" m");
    }
}

void paintSamples(QPainter& p,const Camera& view,const SrFrame& frame)
{
    QPolygonF ground, elevated;
    for (const auto& point : frame.lidar)
    {
        if (point.position.x()<-7 || point.position.x()>70 || std::abs(point.position.y())>27 ||
            view.depth(point.position)<.7) continue;
        if (frame.heightGrid && point.position.z()>.32f)
        {
            const auto from=view.project({point.position.x(),point.position.y(),.03f});
            const auto to=view.project(point.position);
            p.setPen(QPen(QColor(92,152,201,63),1));
            p.drawLine(from,to);
            elevated<<to;
        }
        else ground<<view.project(point.position);
    }
    p.setPen(QPen(QColor(117,175,198,98),2,Qt::SolidLine,Qt::RoundCap));
    p.drawPoints(ground);
    p.setPen(QPen(QColor(130,187,229,147),2,Qt::SolidLine,Qt::RoundCap));
    p.drawPoints(elevated);
    std::array<QPolygonF,3> echoes;
    for (const auto& point : frame.radar)
    {
        if (point.position.x()<-8 || point.position.x()>69 || std::abs(point.position.y())>27 ||
            view.depth(point.position)<.7) continue;
        const auto group=frame.doppler ? (point.value<-.4 ? 0 : point.value>.4 ? 1 : 2) : 0;
        echoes[group]<<view.project(point.position);
    }
    const std::array<QColor,3> colors{QColor(83,228,216,203),QColor(239,157,101,195),QColor(203,211,158,164)};
    for (size_t i=0;i<echoes.size();++i)
    {
        p.setPen(QPen(colors[i],2,Qt::SolidLine,Qt::RoundCap));
        p.drawPoints(echoes[i]);
    }
}
} // namespace

SrView::SrView(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(318,182);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    setToolTip("拖动改变 3D 视角 · 滚轮缩放 · 双击复位");
    setCursor(Qt::OpenHandCursor);
    animate_.setInterval(33);
    connect(&animate_,&QTimer::timeout,this,[this] {
        if (elapsed_.elapsed()>=100 || !isVisible()) animate_.stop();
        update();
    });
}

void SrView::showFrame(SrFrame frame)
{
    previous_=frame.live && frame_.live ? std::move(frame_.objects) : std::vector<SrObject>{};
    frame_=std::move(frame);
    const bool tracks=std::any_of(previous_.cbegin(),previous_.cend(),[](const auto& object){return !object.track.isEmpty();});
    if (tracks && isVisible())
    {
        elapsed_.restart();
        animate_.start();
    }
    else animate_.stop();
    update();
}

void SrView::paintEvent(QPaintEvent*)
{
    QPainter paint(this);
    paint.setRenderHint(QPainter::Antialiasing);
    const QRectF canvas(rect());
    QPainterPath mask;
    mask.addRoundedRect(canvas.adjusted(0,0,-1,-1),9,9);
    paint.setClipPath(mask);
    const Camera camera(canvas,yaw_,zoom_,raise_);
    floor(paint,camera,canvas,frame_.hasData,frame_.decision==2,frame_.nearest);
    paintSamples(paint,camera,frame_);

    Mesh mesh(camera);
    QList<QPair<QPointF,QString>> captions;
    QHash<QString,const SrObject*> previous;
    if (animate_.isActive())
        for (const auto& object : previous_)
            if (!object.track.isEmpty()) previous.insert(object.track,&object);
    const auto phase=animate_.isActive() ? std::min(1.0,elapsed_.elapsed()/95.0) : 1.0;
    for (auto object : frame_.objects)
    {
        const auto* from=previous.value(object.track,nullptr);
        if (from && (object.ground-from->ground).lengthSquared()<25.)
        {
            object.ground=from->ground+(object.ground-from->ground)*phase;
            object.yaw=from->yaw+std::remainder(object.yaw-from->yaw,TAU)*phase;
        }
        if (object.ground.x()<-7 || object.ground.x()>74 || std::abs(object.ground.y())>25) continue;
        mesh.target(object);
        const auto position=modelPoint(object,0,0,object.height+0.25f);
        if (!object.caption.isEmpty() && camera.depth(position)>0.7)
            captions.append({camera.project(position),object.caption});
    }
    mesh.vehicle({QString{},QVector3D(0,0,.07f),5.3f,2.35f,2.46f,0,SrShape::Truck,false,{}},true);
    mesh.paint(paint);

    QFont regular=font();
    regular.setPixelSize(12);
    paint.setFont(regular);
    for (const auto& entry : captions)
    {
        const QRectF badge(entry.first-QPointF(27,13),QSizeF(54,16));
        paint.setPen(Qt::NoPen);
        paint.setBrush(QColor(8,28,46,222));
        paint.drawRoundedRect(badge,3,3);
        paint.setPen(QColor("#d2f0f2"));
        paint.drawText(badge,Qt::AlignCenter,entry.second);
    }
    paint.setPen(QColor("#83c9d1"));
    paint.drawText(QPointF(22,28),frame_.live ? "实时订阅" : frame_.hasData ? "记录回看" : "等待运行");
    QFont numeric=regular;
    numeric.setPixelSize(41);
    numeric.setBold(true);
    paint.setFont(numeric);
    paint.setPen(QColor("#f2f7ff"));
    const auto speed=frame_.speed>=0 ? QString::number(frame_.speed,'f',0) : QString("—");
    paint.drawText(QPointF(20,79),speed);
    const auto used=QFontMetricsF(numeric).horizontalAdvance(speed);
    paint.setFont(regular);
    paint.setPen(QColor("#b1c9d9"));
    paint.drawText(QPointF(used+28,78),"km/h");

    paint.drawText(QRectF(0,18,width()-20,24),Qt::AlignRight|Qt::AlignVCenter,
                   frame_.references ? QString("官方标注 %1").arg(frame_.references) : QString("可视目标 %1").arg(frame_.clusters));
    paint.setPen(QColor("#a0bfce"));
    paint.drawText(QRectF(16,height()-31,width()-32,20),Qt::AlignLeft|Qt::AlignVCenter,
                   "青色车体＝自车  ·  虚线＝前向统计区域");
    if (!frame_.hasData)
    {
        QFont waiting=regular;
        waiting.setPixelSize(16);
        paint.setFont(waiting);
        paint.setPen(QColor("#dbedf4"));
        paint.drawText(canvas.adjusted(12,0,-12,-100),Qt::AlignCenter,"运行场景以接收感知结果");
    }
}

void SrView::wheelEvent(QWheelEvent* event)
{
    zoom_=std::clamp(zoom_*std::pow(1.0014,event->angleDelta().y()),0.74,1.24);
    update();
    event->accept();
}

void SrView::mousePressEvent(QMouseEvent* event)
{
    if (event->button()==Qt::LeftButton) dragStart_=event->position();
}

void SrView::mouseMoveEvent(QMouseEvent* event)
{
    if (!(event->buttons()&Qt::LeftButton)) return;
    const auto delta=event->position()-dragStart_;
    yaw_=std::clamp(yaw_+delta.x()/310.0,-0.58,0.58);
    raise_=std::clamp(raise_+delta.y()/40.0,-1.3,5.0);
    dragStart_=event->position();
    update();
}

void SrView::mouseDoubleClickEvent(QMouseEvent*)
{
    yaw_=raise_=0;
    zoom_=1;
    update();
}
} // namespace console
