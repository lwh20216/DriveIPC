#include "console_views.hpp"
#include "telemetry_table.hpp"
#include "sr_view.hpp"
#include "drive/scene.hpp"
#include "drive/fusion.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFontDatabase>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSet>
#include <QScrollBar>
#include <QScrollArea>
#include <QFileInfo>
#include <QSignalBlocker>
#include <QSlider>
#include <QTabWidget>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <limits>

namespace console
{
QByteArray readFile(const QString& file)
{
    if (file.isEmpty()) return {};
    QFile input(file);
    return input.open(QIODevice::ReadOnly) ? input.readAll() : QByteArray{};
}

QString fileIn(const QString& folder, const QString& file) { return QDir(folder).filePath(file); }
QJsonObject object(const QByteArray& data) { return QJsonDocument::fromJson(data).object(); }

Rows rows(const QByteArray& data)
{
    Rows out;
    const auto lines = data.split('\n');
    for (const auto& line : lines)
        if (!line.isEmpty()) out.append(QString::fromUtf8(line).split('\t'));
    return out;
}

QString portName(const QString& runtime)
{
    QString name = runtime;
    if (name.startsWith("drv-"))
    {
        name.remove(0,4);
        const auto separator=name.lastIndexOf('-');
        if (separator>=0) name.truncate(separator);
    }
    if (name.startsWith("pub-")) return topicName(name.mid(4)) + "发布";
    if (name == "vision") return "视觉处理";
    if (name == "cloud") return "点云处理";
    if (name == "radar") return "毫米波处理";
    if (name == "fusion") return "时空融合与跟踪";
    if (name == "planning") return "离线风险判断";
    if (name == "scene") return "SR 订阅者";
    if (name == "record") return "录制";
    if (name == "monitor") return "监控";
    if (name == "inspect") return "内省采集";
    if (name == "roudi") return "RouDi";
    if (name == "fast") return "快速订阅者";
    if (name == "slow") return "慢速订阅者";
    if (name.startsWith("dynamic")) return "动态订阅者 " + name.section('-',1);
    return name;
}
QString topicName(const QString& stream)
{
    if (stream == "camera") return "相机";
    if (stream == "lidar") return "激光雷达";
    if (stream == "radar") return "毫米波雷达";
    if (stream == "state") return "车辆状态";
    if (stream == "vision") return "视觉结果";
    if (stream == "cloud") return "点云结果";
    if (stream == "radar_summary") return "雷达结果";
    if (stream == "pose") return "定位结果";
    if (stream == "tracks") return "融合目标";
    if (stream == "decision") return "决策结果";
    if (stream == "stress") return "压力测试";
    return stream;
}

QString byteSize(double count)
{
    if (count < 0 || !std::isfinite(count))
        return "—";
    if (count >= 1073741824.0) return QString::number(count / 1073741824.0,'f',2)+" GiB";
    if (count >= 1048576.0) return QString::number(count / 1048576.0,'f',1)+" MiB";
    if (count >= 1024.0) return QString::number(count / 1024.0,'f',0)+" KiB";
    return QString::number(count,'f',0)+" B";
}

namespace
{
struct Coordinates
{
    QRectF area;
    double scale;
    double back,front,side;
    QPointF point(double x, double y) const
    {
        return area.center() + QPointF(-y*scale,-(x-(front+back)/2)*scale);
    }
    QRectF grid() const
    {
        return {point(front,side),point(back,-side)};
    }
};

Coordinates coordinates(const QRectF& rect,bool surround=false)
{
    const auto area = rect.adjusted(21,19,-35,-20);
    const double back=surround ? -54 : -12, front=58, side=surround ? 48 : 29;
    return {area,std::max(0.5,std::min(area.width()/(2*side),area.height()/(front-back))),back,front,side};
}

void drawGrid(QPainter& p, const Coordinates& c)
{
    const auto range = c.grid();
    p.setPen(QPen(QColor("#294756"),1));
    p.setBrush(QColor("#122837"));
    p.drawRect(range);
    for (int x=int(std::ceil(c.back/10))*10;x<c.front;x+=10)
    {
        p.setPen(QPen(QColor(x==0 ? "#61818d" : "#25414f"),1));
        p.drawLine(c.point(x,c.side),c.point(x,-c.side));
        p.setPen(QColor("#9fb9c0"));
        p.drawText(c.point(x,-c.side)+QPointF(6,4),QString::number(x)+" m");
    }
    p.setPen(QPen(QColor("#25414f"),1));
    for (int y=int(std::ceil(-c.side/10))*10;y<c.side;y+=10) p.drawLine(c.point(c.front,y),c.point(c.back,y));
    p.setPen(QPen(QColor("#587583"),1,Qt::DashLine));
    p.drawLine(c.point(c.front,0),c.point(c.back,0));
}
void ego(QPainter& p,const Coordinates& c)
{
    const auto center = c.point(0,0);
    p.setPen(QPen(QColor("#e0f1f5"),1.4));
    p.setBrush(QColor("#29687d"));
    // Diagram marker for the ego origin and heading.
    p.drawRoundedRect(QRectF(center-QPointF(1.25*c.scale,2.6*c.scale),
                            QSizeF(2.5*c.scale,5.2*c.scale)),3,3);
    p.drawLine(center-QPointF(0,5*c.scale),center-QPointF(0,2.8*c.scale));
    p.drawLine(center-QPointF(0,5*c.scale),center-QPointF(-3,4*c.scale));
    p.drawLine(center-QPointF(0,5*c.scale),center-QPointF(3,4*c.scale));
}
QColor radarColor(double speed)
{
    return speed < -0.4 ? QColor("#47d9e2") : speed > 0.4 ? QColor("#ffab70") : QColor("#d0db9c");
}

QWidget* tabPage(QTabWidget* tabs,const QString& name,QVBoxLayout*& out)
{
    auto* panel=new QWidget(tabs);
    out = new QVBoxLayout(panel);
    out->setContentsMargins(14,12,14,12);
    tabs->addTab(panel,name);
    return panel;
}

QTableWidget* table(QWidget* parent, const QStringList& fields)
{
    auto* output = new QTableWidget(parent);
    output->setColumnCount(fields.size());
    output->setHorizontalHeaderLabels(fields);
    output->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    output->verticalHeader()->hide();
    output->setAlternatingRowColors(true);
    output->setSelectionBehavior(QAbstractItemView::SelectRows);
    output->setEditTriggers(QAbstractItemView::NoEditTriggers);
    output->verticalHeader()->setDefaultSectionSize(31);
    return output;
}

void fill(QTableWidget* table, const Rows& data)
{
    const auto point = table->verticalScrollBar()->value();
    table->setRowCount(data.size());
    for (int i=0;i<data.size();++i)
        for (int j=0;j<table->columnCount() && j<data[i].size();++j)
        {
            auto* item = table->item(i,j);
            if (!item)
            {
                item = new QTableWidgetItem;
                table->setItem(i,j,item);
            }
            item->setText(data[i][j]);
            item->setToolTip(data[i][j]);
        }
    table->verticalScrollBar()->setValue(point);
}

QLabel* card(QVBoxLayout* parent, const QString& title)
{
    auto* frame = new QWidget;
    frame->setProperty("card",true);
    auto* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(12,8,12,9);
    auto* heading = new QLabel(title);
    heading->setProperty("muted",true);
    auto* line = new QLabel("—");
    line->setWordWrap(true);
    line->setProperty("value",true);
    layout->addWidget(heading);
    layout->addWidget(line);
    parent->addWidget(frame);
    return line;
}

QString observed(const QString& folder,const QString& name, bool active)
{
    if (folder.isEmpty()) return {};
    const auto current = fileIn(folder,name);
    if (!active)
    {
        const auto duringRun = fileIn(folder,"active-"+name);
        if (QFileInfo::exists(duringRun)) return duringRun;
    }
    return current;
}

QString displayValue(const QJsonObject& o, const char* key, int decimals=0)
{
    const auto entry = o.value(key);
    return entry.isDouble() ? QString::number(entry.toDouble(),'f',decimals) : "—";
}

quint64 utc(const QJsonObject& o) { return o.value("utc_us").toInteger(); }
quint64 distance(quint64 a,quint64 b) { return a >= b ? a-b : b-a; }
} // namespace

QImage radarImage(const QByteArray& packet)
{
    QImage image(750,470,QImage::Format_RGB32);
    image.fill(QColor("#112635"));
    QPainter paint(&image);
    paint.setRenderHint(QPainter::Antialiasing);
    const auto c = coordinates(QRectF(image.rect()),true);
    drawGrid(paint,c);
    try
    {
        const auto count = drive::radarCount(packet.constData(),static_cast<size_t>(packet.size()));
        paint.setClipRect(c.grid());
        for (size_t i=0; i<count; ++i)
        {
            drive::RadarPoint point{};
            std::memcpy(&point,packet.constData()+8+i*sizeof(point),sizeof(point));
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.radial)) continue;
            paint.setPen(QPen(radarColor(point.radial),2.4,Qt::SolidLine,Qt::RoundCap));
            paint.drawPoint(c.point(point.x,point.y));
        }
        paint.setClipping(false);
        ego(paint,c);
    }
    catch (const std::exception&)
    {
        paint.setPen(Qt::white);
        paint.drawText(image.rect(),Qt::AlignCenter,"雷达载荷格式错误");
    }
    paint.end();
    return image;
}

class RoadView final : public QWidget
{
  public:
    explicit RoadView(QWidget* parent = nullptr) : QWidget(parent)
    {
        setMinimumSize(330,168);
        setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    }
    void show(const QJsonArray& lidar,const QJsonArray& radar,bool speed,
              const QJsonArray& truth,const drive::Vehicle& reference,bool showTruth)
    {
        lidar_=lidar;
        radar_=radar;
        speed_=speed;
        truth_=truth;
        reference_=reference;
        showTruth_=showTruth;
        update();
    }
  private:
    void paintEvent(QPaintEvent*) override
    {
        QPainter paint(this);
        paint.setRenderHint(QPainter::Antialiasing);
        paint.fillRect(rect(),QColor("#0d1f2a"));
        const auto c = coordinates(QRectF(rect()).adjusted(0,0,0,-10));
        drawGrid(paint,c);
        paint.setClipRect(c.grid());
        paint.setPen(Qt::NoPen);
        for (const auto cell : lidar_)
        {
            const auto p = cell.toArray();
            if (p.size()!=4 || p[0].isNull() || p[1].isNull()) continue;
            QColor fill("#87a9f5");
            fill.setAlpha(45+int(std::min(140.0,p[3].toDouble()*2.0)));
            paint.setBrush(fill);
            const auto center = c.point(p[0].toDouble(),p[1].toDouble());
            paint.drawRect(QRectF(center-QPointF(c.scale/2,c.scale/2),QSizeF(c.scale,c.scale)));
        }
        paint.setPen(QPen(QColor("#b3c9d2"),1.1,Qt::DashLine));
        const auto forward=std::min(c.front,double(drive::FRONT_LIMIT_M));
        const auto width=drive::FRONT_HALF_WIDTH_M;
        paint.drawLine(c.point(drive::FRONT_START_M,width),c.point(forward,width));
        paint.drawLine(c.point(drive::FRONT_START_M,-width),c.point(forward,-width));
        for (const auto item : radar_)
        {
            const auto p = item.toArray();
            if (p.size()!=4 || p[0].isNull() || p[1].isNull()) continue;
            paint.setPen(QPen(speed_ ? radarColor(p[3].toDouble()) : QColor("#47d9e2"),2.5,Qt::SolidLine,Qt::RoundCap));
            paint.drawPoint(c.point(p[0].toDouble(),p[1].toDouble()));
        }
        if (showTruth_)
        {
            const auto local = [&](double x,double y) {
                const auto dx=x-reference_.x,dy=y-reference_.y;
                const auto cosine=std::cos(reference_.yaw),sine=std::sin(reference_.yaw);
                return QPointF(cosine*dx+sine*dy,-sine*dx+cosine*dy);
            };
            paint.setBrush(Qt::NoBrush);
            const auto anchor = c.grid();
            for (const auto item : truth_)
            {
                const auto box = item.toObject();
                const auto position = local(box["x"].toDouble(),box["y"].toDouble());
                const auto center = c.point(position.x(),position.y());
                if (!anchor.contains(center)) continue;
                const bool person = box["class"].toString().contains("pedestrian");
                const auto yaw = box["yaw"].toDouble()-reference_.yaw;
                const double length = box["l"].toDouble()/2,width = box["w"].toDouble()/2;
                QPolygonF rectangle;
                for (const auto sign : {QPointF(-1,-1),QPointF(1,-1),QPointF(1,1),QPointF(-1,1)})
                {
                    const auto x=length*sign.x(),y=width*sign.y();
                    rectangle.append(c.point(position.x()+x*std::cos(yaw)-y*std::sin(yaw),
                                             position.y()+x*std::sin(yaw)+y*std::cos(yaw)));
                }
                paint.setPen(QPen(person ? QColor("#f8df97") : QColor("#fde1ad"),1.25,Qt::DashLine));
                paint.drawPolygon(rectangle);
                if (position.x()<30 && std::abs(position.y())<20)
                    paint.drawText(center+QPointF(3,-4),person ? "行人" : "车辆");
            }
        }
        paint.setClipping(false);
        ego(paint,c);
        paint.setPen(QColor("#9bb8c2"));
        paint.drawText(QPoint(15,height()-9),"自车坐标  ·  前方朝上  ·  线内为前向统计区域");
        if (lidar_.isEmpty() && radar_.isEmpty())
        {
            paint.setPen(QColor("#e6f2f3"));
            paint.drawText(c.area,Qt::AlignCenter,"运行真实数据后，显示订阅端处理结果");
        }
    }

    QJsonArray lidar_,radar_,truth_;
    bool speed_=false,showTruth_=false;
    drive::Vehicle reference_{};
};

SubscriberPanel::SubscriberPanel(QWidget* parent) : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    clock_ = new QLabel("等待读取 iceoryx 业务主题");
    layout->addWidget(clock_);
    tabs_ = new QTabWidget(this);
    tabs_->setObjectName("viewMode");
    layout->addWidget(tabs_,1);

    QVBoxLayout* overview;
    tabPage(tabs_,"3D SR",overview);
    auto* layerBar=new QHBoxLayout;
    layers_=new QComboBox;
    layers_->addItem("实测感知","perception");
    layers_->addItem("官方标注参考","reference");
    layerBar->addWidget(layers_);
    layerBar->addStretch();
    auto* gestures=new QLabel("拖动旋转 · 滚轮缩放 · 双击复位");
    gestures->setProperty("muted",true);
    layerBar->addWidget(gestures);
    overview->addLayout(layerBar);
    auto* columns = new QHBoxLayout;
    scene_ = new SrView;
    columns->addWidget(scene_,4);
    auto* cards=new QWidget;
    auto* aside = new QVBoxLayout(cards);
    aside->setContentsMargins(0,0,0,0);
    vision_=card(aside,"视觉检测");
    thumbnail_=new QLabel("等待视觉结果");
    thumbnail_->setAlignment(Qt::AlignCenter);
    thumbnail_->setFixedHeight(108);
    thumbnail_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    thumbnail_->setProperty("screen",true);
    aside->addWidget(thumbnail_);
    cloud_=card(aside,"LiDAR 点云聚类");
    radar_=card(aside,"毫米波径向速度");
    pose_=card(aside,"底盘定位与对齐");
    decision_=card(aside,"前向风险判断");
    aside->addStretch();
    auto* scroller=new QScrollArea;
    scroller->setWidgetResizable(true);
    scroller->setFrameShape(QFrame::NoFrame);
    scroller->setMinimumWidth(170);
    scroller->setWidget(cards);
    columns->addWidget(scroller,1);
    overview->addLayout(columns,1);
    legend_ = new QLabel;
    legend_->setWordWrap(true);
    overview->addWidget(legend_);
    timing_=new QLabel;
    timing_->setWordWrap(true);
    overview->addWidget(timing_);

    QVBoxLayout* planar;
    tabPage(tabs_,"二维俯视",planar);
    road_=new RoadView;
    planar->addWidget(road_,1);
    planarStatus_=new QLabel;
    planar->addWidget(planarStatus_);
    showLabels_=new QCheckBox("叠加数据集标注（参考层）");
    showLabels_->setChecked(false);
    planar->addWidget(showLabels_);
    QVBoxLayout* targetLayout;
    tabPage(tabs_,"融合目标明细",targetLayout);
    targetStatus_=new QLabel;
    targetStatus_->setWordWrap(true);
    targetLayout->addWidget(targetStatus_);
    targets_=table(this,{"跟踪 ID","类别","前向 / 横向 (m)","纵向速度 (m/s)","雷达径向 (m/s)","观测来源"});
    targetLayout->addWidget(targets_,1);
    QVBoxLayout* raw;
    tabPage(tabs_,"原始订阅快照",raw);
    auto* provenance = new QLabel("scene 进程从 iceoryx 取样后保存的 JSON，包含采集时间、序号和处理结果。");
    provenance->setWordWrap(true);
    raw->addWidget(provenance);
    raw_=new QPlainTextEdit;
    raw_->setReadOnly(true);
    raw_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    raw->addWidget(raw_,1);

    timeline_=new QLabel("等待采样");
    layout->addWidget(timeline_);
    connect(layers_,&QComboBox::currentIndexChanged,this,[this] { display(latest_); });
    connect(showLabels_,&QCheckBox::toggled,this,[this] { display(latest_); });
    connect(tabs_,&QTabWidget::currentChanged,this,[this] { display(latest_); });
}

void SubscriberPanel::loadDataset(const QString& manifest,const drive::Dataset* source,const std::vector<drive::Event>& states)
{
    annotations_=manifest.isEmpty() ? QJsonArray{} :
        object(readFile(fileIn(QFileInfo(manifest).absolutePath(),"annotations.json")))["frames"].toArray();
    showLabels_->setVisible(!annotations_.empty());
    if (annotations_.empty()) layers_->setCurrentIndex(0);
    layers_->setItemData(1,annotations_.empty() ? QVariant(0) : QVariant{},Qt::UserRole-1);
    states_.clear();
    for (const auto& event : states)
    {
        if (!source || annotations_.empty() || event.size!=sizeof(drive::Vehicle)) continue;
        drive::Vehicle pose{};
        source->read(event,&pose);
        states_.push_back({event.stamp,pose});
    }
    display(latest_);
}

void SubscriberPanel::refresh(const QString& directory,bool active)
{
    if (current_ != directory)
    {
        current_=directory;
        latest_.clear();
        snapshots_.clear();
        historyLoaded_=false;
        shownSnapshot_=-1;
        display({});
    }
    active_=active;
    if (directory.isEmpty())
    {
        timeline_->setText("等待运行场景");
        return;
    }
    if (active)
    {
        historyLoaded_=false;
        const auto message=readFile(fileIn(directory,"scene.json"));
        if (message!=latest_) display(message);
        timeline_->setText("实时取样");
        return;
    }
    if (!historyLoaded_)
    {
        historyLoaded_=true;
        indexHistory();
        if (!snapshots_.isEmpty())
            selectHistory(static_cast<int>(snapshots_.size()-1));
        else
        {
            display(readFile(fileIn(directory,"scene.json")));
            timeline_->setText(latest_.isEmpty() ? "无订阅快照" : "末次采样");
        }
    }
}

void SubscriberPanel::indexHistory()
{
    snapshots_.clear();
    shownSnapshot_=-1;
    QFile records(fileIn(current_,"scene-history.jsonl"));
    QFile index(fileIn(current_,"scene-history.index"));
    if (!records.open(QIODevice::ReadOnly)) return;
    if (index.open(QIODevice::ReadOnly))
    {
        while (!index.atEnd())
        {
            const auto fields=index.readLine().trimmed().split('\t');
            if (fields.size()!=2) continue;
            bool a=false,b=false;
            const auto time=fields[0].toULongLong(&a);
            const auto position=fields[1].toLongLong(&b);
            if (a && b && position>=0 && position<records.size()) snapshots_.append({time,position});
        }
    }
    else
    {
        quint64 last=0;
        while (!records.atEnd())
        {
            const auto position=records.pos();
            const auto streams=object(records.readLine())["streams"].toObject();
            if (streams.isEmpty()) continue;
            for (const auto& value:streams) last=std::max(last,utc(value.toObject()));
            snapshots_.append({last,position});
        }
    }
}

void SubscriberPanel::selectHistory(int index)
{
    if (index<0 || index>=snapshots_.size() || shownSnapshot_==index) return;
    QFile input(fileIn(current_,"scene-history.jsonl"));
    if (!input.open(QIODevice::ReadOnly) || !input.seek(snapshots_[index].offset)) return;
    display(input.readLine());
    shownSnapshot_=index;
    timeline_->setText(QString("订阅快照 %1 / %2").arg(index+1).arg(snapshots_.size()));
}

void SubscriberPanel::seekArchive(double position)
{
    if (!active_ && !snapshots_.isEmpty()) selectHistory(qRound((snapshots_.size()-1)*std::clamp(position,0.0,1.0)));
}

void SubscriberPanel::seekTime(quint64 time)
{
    if (active_ || snapshots_.isEmpty()) return;
    const auto upper=std::upper_bound(snapshots_.cbegin(),snapshots_.cend(),time,
        [](quint64 value,const Snapshot& sample) { return value<sample.time; });
    if (upper==snapshots_.cbegin())
    {
        shownSnapshot_=-1;
        display({});
        timeline_->setText("此时刻尚无订阅结果");
        return;
    }
    selectHistory(int(upper-snapshots_.cbegin())-1);
}

void SubscriberPanel::selectLayer(const QString& layer)
{
    const auto index=layers_->findData(layer);
    if (index>=0) layers_->setCurrentIndex(index);
}

void SubscriberPanel::showRaw() { tabs_->setCurrentIndex(3); }

bool SubscriberPanel::measuredPose(quint64 stamp,drive::Vehicle& pose) const
{
    if (!stamp || states_.empty()) return false;
    auto nearest=std::lower_bound(states_.begin(),states_.end(),stamp,
        [](const TimedPose& item,quint64 time){return item.time<time;});
    if (nearest==states_.end() || (nearest!=states_.begin() &&
        distance(std::prev(nearest)->time,stamp)<distance(nearest->time,stamp))) --nearest;
    if (distance(nearest->time,stamp)>100000) return false;
    pose=nearest->data;
    return true;
}

QJsonArray SubscriberPanel::referenceObjects(quint64 stamp,quint64& gap) const
{
    QJsonObject before,after;
    for (const auto value : annotations_)
    {
        const auto frame=value.toObject();
        if (utc(frame)<=stamp) before=frame;
        if (utc(frame)>=stamp) { after=frame; break; }
    }
    const auto a=utc(before),b=utc(after);
    const bool useBefore=!b || (a && stamp-a<=b-stamp);
    const auto nearest=useBefore ? a : b;
    if (!nearest || distance(nearest,stamp)>300000) return {};
    gap=distance(nearest,stamp);
    const auto base=useBefore ? before["boxes"].toArray() : after["boxes"].toArray();
    if (!a || !b || b<=a || b-a>550000) return base;

    QHash<QString,QJsonObject> match;
    for (const auto entry : (useBefore ? after["boxes"].toArray() : before["boxes"].toArray()))
    {
        const auto obj=entry.toObject();
        const auto id=obj["id"].toString();
        if (!id.isEmpty()) match.insert(id,obj);
    }
    const auto blend=double(gap)/double(b-a);
    QJsonArray result;
    for (const auto entry : base)
    {
        auto box=entry.toObject();
        const auto other=match.value(box["id"].toString());
        if (!other.isEmpty())
        {
            for (const auto axis : {"x","y","z"})
                box[axis]=box[axis].toDouble()+blend*(other[axis].toDouble()-box[axis].toDouble());
            const auto angle=box["yaw"].toDouble();
            box["yaw"]=angle+blend*std::remainder(other["yaw"].toDouble()-angle,6.283185307179586);
        }
        result.append(box);
    }
    return result;
}

void SubscriberPanel::display(const QByteArray& row)
{
    latest_=row;
    const auto snapshot=object(row);
    const auto streams=snapshot["streams"].toObject();
    const auto vision=streams["vision"].toObject(),cloud=streams["cloud"].toObject(),
               radar=streams["radar_summary"].toObject(),pose=streams["pose"].toObject(),
               decision=streams["decision"].toObject(),tracks=streams["tracks"].toObject();
    if (tabs_->currentIndex()==3)
    {
        const QString pretty=QString::fromUtf8(QJsonDocument(snapshot).toJson());
        if (raw_->toPlainText()!=pretty) raw_->setPlainText(pretty);
    }

    const bool fused=snapshot["schema"].toInt()>=2;
    const bool sameDecision=utc(tracks) && utc(tracks)==utc(decision) && tracks["seq"]==decision["seq"];
    const auto objects=tracks["objects"].toArray();
    const auto warnId=sameDecision && decision["count"].toInt()==2 ? decision["track_id"].toInt() : 0;
    const auto label=[](const QString& type) {
        if (type=="person") return QString("行人");
        if (type=="car") return QString("小汽车");
        if (type=="bus") return QString("客车");
        if (type=="truck") return QString("卡车");
        if (type=="bicycle") return QString("自行车");
        if (type=="motorcycle") return QString("摩托车");
        return QString("障碍物");
    };
    clock_->setText(streams.empty() ? "等待读取 iceoryx 业务主题"
                     : QString("SR 订阅进程 PID %1  ·  %2 / %3 路业务输出%4")
                         .arg(snapshot["observer_pid"].toInteger()).arg(streams.size()).arg(fused ? 6 : 5)
                         .arg(active_ ? "  ·  实时" : "  ·  运行记录"));
    vision_->setText(vision.empty() ? "等待相机处理" : fused
        ? vision["model"].isString() ? QString("NanoDet · %1 个检测框").arg(displayValue(vision,"count")) : "模型停用 · 相机预览"
        : QString("V3.0 亮度 %1").arg(displayValue(vision,"a",1)));
    cloud_->setText(cloud.empty() ? "等待点云处理" : QString("%1 个聚类 · %2 个非地面点")
                    .arg(cloud["obstacles"].toArray().size()).arg(displayValue(cloud,"count")));
    radar_->setText(radar.empty() ? "等待雷达处理" : QString("%1 个回波 · %2 个关联目标")
                    .arg(displayValue(radar,"count")).arg(std::count_if(objects.begin(),objects.end(),[](const QJsonValue& item) {
                        return item.toObject()["flags"].toInt() & drive::TRACK_RADAR;
                    })));
    pose_->setText(pose.empty() ? "等待底盘位姿" : QString("%1 km/h   ·   航向 %2°")
                   .arg(pose["speed"].toDouble()*3.6,0,'f',1).arg(pose["yaw"].toDouble()*180/3.141592653589793,0,'f',1));
    if (fused && sameDecision)
    {
        const QStringList labels{"位姿缺失","走廊内无告警","前向风险提示"};
        QString value=labels.value(decision["count"].toInt(),"未知诊断码");
        if (decision["track_id"].toInt()>0)
        {
            value+=QString(" · #%1 · %2 m").arg(decision["track_id"].toInt()).arg(decision["a"].toDouble(),0,'f',1);
            if (decision["ttc_s"].isDouble()) value+=QString(" · TTC %1 s").arg(decision["ttc_s"].toDouble(),0,'f',1);
        }
        decision_->setText(value);
    }
    else
    {
        const QStringList labels{"等待输入对齐","前向规则未命中","前向近点命中"};
        decision_->setText(fused || decision.empty() ? "等待同帧决策" : labels.value(decision["count"].toInt()));
    }

    if (tabs_->currentIndex()==0)
    {
        const auto thumb=vision["thumbnail"].toObject();
        const auto w=thumb["w"].toInt(),h=thumb["h"].toInt();
        const auto gray=QByteArray::fromHex(thumb["gray_hex"].toString().toLatin1());
        if (w>0 && w<=320 && h>0 && h<=240 && gray.size()==w*h)
        {
            const QImage image(reinterpret_cast<const uchar*>(gray.constData()),w,h,w,QImage::Format_Grayscale8);
            auto bitmap=QPixmap::fromImage(image).scaled(thumbnail_->size(),Qt::KeepAspectRatio,Qt::SmoothTransformation);
            QPainter painter(&bitmap);
            painter.setPen(QPen(QColor("#67f3d2"),1.25));
            const auto sx=bitmap.width()/std::max(1.0,vision["image_w"].toDouble());
            const auto sy=bitmap.height()/std::max(1.0,vision["image_h"].toDouble());
            for (const auto item : vision["detections"].toArray())
            {
                const auto d=item.toObject();
                const QPointF a(d["left"].toDouble()*sx,d["top"].toDouble()*sy);
                const QPointF b(d["right"].toDouble()*sx,d["bottom"].toDouble()*sy);
                painter.drawRect(QRectF(a,b));
            }
            painter.end();
            thumbnail_->setPixmap(bitmap);
        }
        else
        {
            thumbnail_->clear();
            thumbnail_->setText("等待视觉结果");
        }
    }

    const auto ref=utc(tracks) ? utc(tracks) : utc(pose) ? utc(pose) : utc(cloud);
    const auto age=[ref](quint64 stamp) {
        return ref && stamp ? QString::number((double(stamp)-double(ref))/1000,'f',1)+" ms" : "—";
    };
    const auto syncFlags=tracks["flags"].toInt();
    const auto synchronization=QString("以 LiDAR 帧为基准 · 相机 %1 · 雷达 %2 · 底盘 %3")
        .arg(age(tracks["camera_us"].toInteger()),age(tracks["radar_us"].toInteger()),
             tracks["pose_valid"].toBool() ? "已匹配" : "缺失")
        +(syncFlags & drive::SYNC_CALIBRATED ? QString{} : " · 缺少相机外参")
        +(syncFlags & drive::SYNC_DEADLINE ? " · 等待超时" : "");
    if (tabs_->currentIndex()==2)
    {
        Rows data;
        for (const auto item : objects)
        {
            const auto target=item.toObject();
            const auto flags=target["flags"].toInt();
            const auto id=target["id"].toInt();
            data.append({id>0 ? QString("#%1%2").arg(id).arg(id==warnId ? " · 风险" : flags & drive::TRACK_CONFIRMED ? "" : " · 单帧") : "—",
                         label(target["class"].toString()),
                         QString("%1 / %2").arg(displayValue(target,"x",1),displayValue(target,"y",1)),
                         displayValue(target,"vx_mps",1),displayValue(target,"radial_mps",1),
                         QString("LiDAR")+(flags & drive::TRACK_CAMERA ? " + 相机" : "")
                                         +(flags & drive::TRACK_RADAR ? " + 雷达" : "")});
        }
        targetStatus_->setText(tracks.isEmpty() ? "等待融合进程发布三维目标" : synchronization);
        fill(targets_,data);
        return;
    }
    if (tabs_->currentIndex()==3) return;

    quint64 closest=0;
    drive::Vehicle reference{};
    const bool hasReference=measuredPose(ref,reference);
    const auto labels=hasReference ? referenceObjects(ref,closest) : QJsonArray{};
    const auto layer=layers_->currentData().toString();
    const bool velocity=radar["radial_velocity"].toBool();
    if (tabs_->currentIndex()==1)
    {
        road_->show(cloud["points"].toArray(),radar["points"].toArray(),velocity,labels,reference,showLabels_->isChecked());
        planarStatus_->setText(QString("传感器帧时间相对当前 LiDAR 融合帧 · LiDAR %1 · 毫米波 %2")
                              .arg(age(utc(cloud)),age(utc(radar))));
        return;
    }
    legend_->setText(layer=="reference" ? "官方标注参考层 · 来自数据集关键帧" :
        "车形来自相机识别与 LiDAR 关联 · 青色框为未分类障碍 · 橙色为前向风险目标");
    timing_->setText(layer=="reference" ? QString("标注关键帧时间差 %1").arg(labels.empty() ? "—" : QString::number(closest/1000)+" ms")
        : fused ? synchronization : "V3.0 归档 · 原点云聚类");

    SrFrame frame;
    frame.doppler=velocity;
    frame.hasData=fused ? !tracks.empty() : !streams.empty();
    frame.live=active_;
    frame.heightGrid=cloud["height_grid"].toBool();
    frame.speed=tracks["speed"].isDouble() ? tracks["speed"].toDouble()*3.6
        : pose["speed"].isDouble() ? pose["speed"].toDouble()*3.6 : -1;
    frame.nearest=!fused ? cloud["a"].toDouble(-1) : -1;
    frame.decision=(!fused || sameDecision) && layer!="reference" ? decision["count"].toInt(-1) : -1;
    const auto worldToView=[&](double x,double y,double z) {
        const auto dx=x-reference.x,dy=y-reference.y;
        const auto c=std::cos(reference.yaw),s=std::sin(reference.yaw);
        return QVector3D(c*dx+s*dy,-s*dx+c*dy,z-reference.z);
    };
    const auto samples=[](const QJsonArray& points,std::vector<SrSample>& output) {
        output.reserve(points.size());
        for (const auto point : points)
        {
            const auto xyz=point.toArray();
            if (xyz.size()!=4 || !xyz[0].isDouble() || !xyz[1].isDouble() || !xyz[2].isDouble()) continue;
            output.push_back({QVector3D(xyz[0].toDouble(),xyz[1].toDouble(),xyz[2].toDouble()),float(xyz[3].toDouble())});
        }
    };
    if (layer!="reference")
    {
        if (!fused || (utc(cloud) && utc(cloud)==ref)) samples(cloud["points"].toArray(),frame.lidar);
        if (!fused || (utc(radar) && utc(radar)==ref)) samples(radar["points"].toArray(),frame.radar);
        for (const auto value : (fused ? objects : cloud["obstacles"].toArray()))
        {
            const auto box=value.toObject();
            const auto x=box["x"].toDouble(),y=box["y"].toDouble(),height=box["h"].toDouble();
            const auto id=box["id"].toInt();
            if (x<-7 || x>74 || std::abs(y)>25 || height<=0) continue;
            const auto category=box["class"].toString();
            auto shape=SrShape::Obstacle;
            if (category=="car") shape=SrShape::Car;
            else if (category=="truck" || category=="bus") shape=SrShape::Truck;
            else if (category=="person") shape=SrShape::Pedestrian;
            else if (category=="bicycle" || category=="motorcycle") shape=SrShape::Cycle;
            const bool warning=id>0 && id==warnId;
            if (warning) frame.nearest=x;
            const auto tag=id>0 && (warning || (shape!=SrShape::Obstacle && x<50)) ? QString("#%1").arg(id) : QString{};
            frame.objects.push_back({id>0 ? QString::number(id) : QString{},QVector3D(x,y,box["z"].toDouble()-(fused ? height/2 : 0)),
                float(std::max(0.12,box["l"].toDouble())),float(std::max(0.12,box["w"].toDouble())),float(height),
                float(box["yaw"].toDouble()),shape,warning,tag});
            ++frame.clusters;
        }
    }
    else
    {
        for (const auto entry : labels)
        {
            const auto box=entry.toObject();
            const auto category=box["class"].toString();
            if (category=="vehicle.ego_trailer") continue;
            auto shape=SrShape::Car;
            if (category.contains("pedestrian")) shape=SrShape::Pedestrian;
            else if (category.contains("cycle")) shape=SrShape::Cycle;
            else if (category.contains("truck") || category.contains("bus") || category.contains("trailer")) shape=SrShape::Truck;
            const auto h=box["h"].toDouble(),l=box["l"].toDouble(),w=box["w"].toDouble();
            if (h<=0 || l<=0 || w<=0 || !box["z"].isDouble()) continue;
            const auto ground=worldToView(box["x"].toDouble(),box["y"].toDouble(),box["z"].toDouble()-h/2);
            if (ground.x()<-7 || ground.x()>74 || std::abs(ground.y())>25) continue;
            frame.objects.push_back({box["id"].toString(),ground,float(l),float(w),float(h),
                                     float(box["yaw"].toDouble()-reference.yaw),shape,false,{}});
            ++frame.references;
        }
    }
    scene_->showFrame(std::move(frame));
}

namespace
{
QString appKey(QString runtime)
{
    if (runtime.startsWith("drv-") && runtime.lastIndexOf('-')>=4)
        return runtime.mid(4,runtime.lastIndexOf('-')-4);
    return runtime;
}

QProgressBar* bar(QWidget* parent,QTableWidget* table,int row,int col,int max,int level,const QString& title)
{
    auto* result=qobject_cast<QProgressBar*>(table->cellWidget(row,col));
    if (!result)
    {
        result=new QProgressBar(parent);
        result->setMinimumHeight(18);
        table->setCellWidget(row,col,result);
    }
    result->setRange(0,std::max(1,max));
    result->setValue(std::clamp(level,0,std::max(1,max)));
    result->setFormat(title);
    return result;
}
} // namespace

class RouteView final : public QWidget
{
  public:
    explicit RouteView(QWidget* parent=nullptr) : QWidget(parent) { setMinimumHeight(119); }
    void showRoute(const QString& topic,const QStringList& pubs,const QList<QPair<QString,bool>>& subs)
    {
        topic_=topic;
        publishers_=pubs;
        subscribers_=subs;
        update();
    }

  private:
    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QColor("#d5e2eb"));
        p.setBrush(Qt::white);
        p.drawRoundedRect(rect().adjusted(1,1,-1,-1),6,6);
        if (topic_.isEmpty())
        {
            p.setPen(QColor("#536a7b"));
            p.drawText(rect(),Qt::AlignCenter,"运行后选择主题查看实际进程关系");
            return;
        }
        const int center=width()/2, nodeWidth=std::min(225,width()/4);
        const int nodeHeight=22, gap=5;
        const auto box=[&](int x,int row,int count) {
            return QRect(x,height()/2-(count*(nodeHeight+gap)-gap)/2+row*(nodeHeight+gap),nodeWidth,nodeHeight);
        };
        const QRect middle(center-90,height()/2-16,180,32);
        const auto edge=[&](QPoint from,QPoint to,bool sampled) {
            p.setPen(QPen(QColor(sampled ? "#208999" : "#90a6b4"),1.6,sampled ? Qt::SolidLine : Qt::DashLine));
            QPainterPath line(from);
            const double bend=(from.x()+to.x())/2.0;
            line.cubicTo(QPointF(bend,from.y()),QPointF(bend,to.y()),QPointF(to));
            p.drawPath(line);
            p.drawLine(to-QPoint(6,3),to);
            p.drawLine(to-QPoint(6,-3),to);
        };
        const auto node=[&](QRect bounds,const QString& text,bool sampled) {
            p.setPen(QColor(sampled ? "#8ec6ce" : "#c2d3df"));
            p.setBrush(QColor(sampled ? "#e2f3f4" : "#f0f5f8"));
            p.drawRoundedRect(bounds,4,4);
            p.setPen(QColor("#21445d"));
            p.drawText(bounds,Qt::AlignCenter,text);
        };
        for (int i=0;i<publishers_.size();++i)
        {
            const auto bounds=box(16,i,publishers_.size());
            edge({bounds.right(),bounds.center().y()},{middle.left(),middle.center().y()},false);
            node(bounds,publishers_[i],false);
        }
        for (int i=0;i<subscribers_.size();++i)
        {
            const auto bounds=box(width()-nodeWidth-16,i,subscribers_.size());
            edge({middle.right(),middle.center().y()},{bounds.left(),bounds.center().y()},subscribers_[i].second);
            node(bounds,subscribers_[i].first,subscribers_[i].second);
        }
        node(middle,topic_+" · IPC 主题",true);
    }

    QString topic_;
    QStringList publishers_;
    QList<QPair<QString,bool>> subscribers_;
};

TelemetryPanel::TelemetryPanel(Page page,TraceIndex& traces,QWidget* parent)
    : QWidget(parent),page_(page),traces_(traces)
{
    auto* layout=new QVBoxLayout(this);
    layout->setContentsMargins(4,4,4,4);
    tabs_=new QTabWidget(this);
    tabs_->setObjectName("viewMode");
    layout->addWidget(tabs_);
    QVBoxLayout* overviewLayout;
    tabPage(tabs_,"易读视图",overviewLayout);
    auto* scroll=new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* summaryBody=new QWidget(scroll);
    scroll->setWidget(summaryBody);
    overviewLayout->addWidget(scroll,1);
    auto* summary=new QVBoxLayout(summaryBody);
    summary->setContentsMargins(2,2,2,2);
    stamp_=new QLabel("运行后查看实测数据");
    stamp_->setProperty("muted",true);
    stamp_->setWordWrap(true);
    auto* heading = new QHBoxLayout;
    heading->addWidget(stamp_, 1);
    summary->addLayout(heading);
    auto* tiles=new QHBoxLayout;
    summary->addLayout(tiles);
    QStringList names,headers;
    if (page_==Page::Topology)
    {
        names={"已观察主题","发布端口","订阅端口"};
        headers={"主题","发布进程","订阅进程","实际取样","发布速率 · 最近 1 s"};
        files_={{"RouDi 端口","ports.tsv"},{"订阅队列","queues.tsv"},{"服务发现","discovery.tsv"},
                {"RouDi 吞吐","throughput.tsv"},{"应用取样","@traces"}};
    }
    else if (page_==Page::Memory)
    {
        names={"有内省的内存池","同一 Chunk 的消费证据","共享内存用量"};
        headers={"池组","每块大小","已使用 / 总量","最低空闲"};
        files_={{"池快照","pools.tsv"},{"池历史","pool-history.tsv"},{"共享内存映射","maps.tsv"},{"Chunk 事件","@traces"}};
    }
    else
    {
        names={"/dev/shm 使用量","可用系统内存","采集进程 / 线程"};
        headers={"进程","PID","状态","CPU · 单核基准","线程","RSS","PSS"};
        files_={{"进程采样","processes.tsv"},{"系统采样","system.tsv"},{"共享内存映射","maps.tsv"}};
    }
    for (int i=0;i<3;++i)
    {
        auto* stack=new QVBoxLayout;
        summary_[i]=card(stack,names[i]);
        tiles->addLayout(stack,1);
    }
    message_=new QLabel;
    message_->setWordWrap(true);
    summary->addWidget(message_);
    if (page_==Page::Topology)
    {
        route_=new RouteView;
        summary->addWidget(route_);
    }
    primary_=table(this,headers);
    summary->addWidget(primary_,1);
    if (page_==Page::Topology)
        connect(primary_,&QTableWidget::currentCellChanged,this,[this] { topology(folder_,active_); });
    if (page_==Page::Memory)
    {
        auto* details=new QTabWidget;
        QVBoxLayout *sampleLayout,*mappingLayout;
        tabPage(details,"同一 Chunk 的收发记录",sampleLayout);
        tabPage(details,"进程共享内存映射",mappingLayout);
        secondary_=table(this,{"样本","共享段 / 偏移","发布端 → 已取样进程","已记录的本地释放"});
        filter_ = new QComboBox;
        filter_->setObjectName("chunkFilter");
        filter_->addItem("全部主题", QString{});
        for (const auto kind : {drive::Kind::Lidar, drive::Kind::Camera, drive::Kind::Radar, drive::Kind::State,
                                drive::Kind::Vision, drive::Kind::Cloud, drive::Kind::RadarResult, drive::Kind::Pose,
                                drive::Kind::Tracks, drive::Kind::Decision, drive::Kind::Stress})
        {
            const auto stream = QString::fromLatin1(drive::name(kind));
            filter_->addItem(topicName(stream), stream);
        }
        recent_ = new QPushButton("收发时间线");
        recent_->setObjectName("primary");
        heading->addWidget(filter_);
        heading->addWidget(recent_);
        connect(recent_, &QPushButton::clicked, this, [this] { showChunk(0); });
        sampleLayout->addWidget(new QLabel("最近 12 条匹配记录 · 双击或按回车查看指定样本"));
        secondary_->setObjectName("chunkTable");
        sampleLayout->addWidget(secondary_);
        connect(filter_, &QComboBox::currentIndexChanged, this, [this] { memory(folder_, active_); });
        connect(secondary_, &QTableWidget::cellActivated, this, [this](int row, int) { showChunk(row); });
        mappings_=table(this,{"进程","PID","共享段文件","虚拟地址范围","映射长度"});
        mappingLayout->addWidget(mappings_);
        auto* mappingHelp=new QLabel("同一共享段在各进程的虚拟地址可以不同。映射长度表示地址范围，占用内存请查看系统资源页的 PSS。");
        mappingHelp->setWordWrap(true);
        mappingLayout->addWidget(mappingHelp);
        summary->addWidget(details,2);
    }

    QVBoxLayout* rawLayout;
    tabPage(tabs_,"原始数据",rawLayout);
    raw_=new RawTelemetry(files_,this);
    rawLayout->addWidget(raw_,1);
    connect(tabs_,&QTabWidget::currentChanged,this,[this] { refresh(folder_,active_); });
    overview({},false);
}

void TelemetryPanel::refresh(const QString& folder,bool active)
{
    folder_=folder;
    active_=active;
    if (tabs_->currentIndex()==0) overview(folder,active);
    else rawView(folder,active);
}

void TelemetryPanel::overview(const QString& folder,bool active)
{
    stamp_->setText(folder.isEmpty() ? "运行后查看实测数据" :
                    active ? "实时采样  ·  RouDi / Linux" : "运行记录  ·  运行期间保存的最后快照");
    if (page_==Page::Topology) topology(folder,active);
    else if (page_==Page::Memory) memory(folder,active);
    else resources(folder,active);
}

void TelemetryPanel::rawView(const QString& folder,bool active)
{
    raw_->refresh(folder,active);
}

void TelemetryPanel::topology(const QString& folder,bool active)
{
    struct Route
    {
        QStringList pubs,subs;
        QSet<QString> observed;
        quint64 bytes=0;
        int packets=0;
    };
    QMap<QString,Route> routes;
    int publishers=0, subscribers=0;
    for (const auto& line : rows(readFile(observed(folder,"ports.tsv",active))))
    {
        if (line.size()!=5 || (line[0]!="PUB" && line[0]!="SUB")) continue;
        auto& route=routes[line[4]];
        if (line[0]=="PUB")
        {
            route.pubs.append(line[2]);
            ++publishers;
        }
        else
        {
            route.subs.append(line[2]);
            ++subscribers;
        }
    }
    traces_.refresh(folder);
    const auto& trace=traces_.events();
    quint64 lastPublish=0;
    for (const auto& line : trace)
        if (line.type=="publish") lastPublish=std::max(lastPublish,line.ns);
    // A completed run keeps the final publication window. A live view ages out stalled streams.
    const auto right=active ? drive::ns() : lastPublish;
    const auto left=right>1000000000ULL ? right-1000000000ULL : 0;
    for (const auto& line : trace)
    {
        auto route=routes.find(line.stream);
        if (route==routes.end()) continue;
        if (line.type=="take") route->observed.insert(line.node);
        else if (line.type=="publish" && line.ns>=left && line.ns<=right)
        {
            route->bytes+=line.bytes;
            ++route->packets;
        }
    }
    Rows result;
    const auto* selectedItem=primary_->item(primary_->currentRow(),0);
    const auto previous=selectedItem ? selectedItem->data(Qt::UserRole).toString() : QString{};
    int selected=0;
    for (auto it=routes.cbegin(); it!=routes.cend(); ++it)
    {
        const auto& route=it.value();
        QStringList pubs,subs;
        int takes=0;
        for (const auto& name : route.pubs) pubs.append(portName(name));
        for (const auto& name : route.subs)
        {
            subs.append(portName(name));
            takes+=route.observed.contains(appKey(name));
        }
        if (it.key()==previous) selected=result.size();
        result.append({topicName(it.key()),
                       pubs.isEmpty() ? "—" : pubs.join(" / "),
                       subs.isEmpty() ? "—" : subs.join(" / "),
                       takes ? QString("%1 / %2 个订阅者").arg(takes).arg(route.subs.size()) : "暂无记录",
                       lastPublish ? QString("%1 帧/s  ·  %2/s").arg(route.packets).arg(byteSize(route.bytes)) : "—"});
    }
    const QSignalBlocker blockSelection(primary_);
    fill(primary_,result);
    int index=0;
    for (auto it=routes.cbegin(); it!=routes.cend(); ++it,++index)
    {
        primary_->item(index,0)->setData(Qt::UserRole,it.key());
        if (selected!=index) continue;
        QStringList sources;
        QList<QPair<QString,bool>> targets;
        for (const auto& name : it->pubs) sources.append(portName(name));
        for (const auto& name : it->subs) targets.append({portName(name),it->observed.contains(appKey(name))});
        route_->showRoute(topicName(it.key()),sources,targets);
        if (primary_->currentRow()!=index) primary_->setCurrentCell(index,0);
    }
    if (result.empty()) route_->showRoute({}, {}, {});
    summary_[0]->setText(QString::number(routes.size()));
    summary_[1]->setText(QString::number(publishers));
    summary_[2]->setText(QString::number(subscribers));
    message_->setText("选中主题查看通信关系，蓝绿色连线表示订阅者有 take 记录。发布速率按最近 1 秒内的消息数和载荷计算。");
}

void TelemetryPanel::memory(const QString& folder,bool active)
{
    Rows pools;
    QList<QPair<int,int>> ranges;
    auto samples=rows(readFile(observed(folder,"pools.tsv",active)));
    samples.erase(std::remove_if(samples.begin(),samples.end(),[](const auto& row) {
        return row.size()!=6 || row[0]=="snapshot_ns";
    }),samples.end());
    std::stable_sort(samples.begin(),samples.end(),[](const auto& left,const auto& right) {
        return left[1].toInt()>right[1].toInt();
    });
    for (const auto& row : samples)
    {
        const int used=row[3].toInt(),total=row[4].toInt();
        ranges.append({used,total});
        pools.append({row[1],byteSize(row[2].toDouble()),QString("%1 / %2").arg(used).arg(total),row[5]});
    }
    fill(primary_,pools);
    for (int i=0;i<ranges.size();++i)
        bar(this,primary_,i,2,ranges[i].second,ranges[i].first,pools[i][2]);
    summary_[0]->setText(QString::number(pools.size()));

    traces_.refresh(folder);
    int failures=0,recovered=0;
    for (const auto& row : traces_.events())
    {
        failures += row.type=="loan_failed";
        recovered += row.type=="recovered";
    }
    const auto& matches=traces_.fanout();
    const QString stream=filter_->currentData().toString();
    Rows evidence;
    displayed_.clear();
    for (const auto& sample : matches)
    {
        const auto& pub=sample.publish;
        if (!stream.isEmpty() && pub.stream!=stream) continue;
        QStringList names;
        int releases=0;
        for (const auto& reader : sample.readers)
        {
            names.append(portName(reader.take.node));
            releases += reader.releaseNs!=0;
        }
        names.sort();
        evidence.append({topicName(pub.stream)+" #"+QString::number(pub.sequence),
                         QString("%1  /  0x%2").arg(pub.segment).arg(pub.offset,0,16),
                         portName(pub.node)+"  →  "+names.join(" / "),
                         QString("%1 / %2 个取样进程").arg(releases).arg(names.size())});
        displayed_.append(sample);
        if (evidence.size()>=12) break;
    }
    fill(secondary_,evidence);
    recent_->setEnabled(!evidence.isEmpty());
    recent_->setText(evidence.isEmpty() ? "暂无多端收发记录" : "收发时间线 · " + evidence.front().front());
    QHash<QString,QString> names;
    for (const auto& row : rows(readFile(observed(folder,"processes.tsv",active))))
        if (row.size()==7 && row[0]!="pid") names.insert(row[0],portName(row[1]));
    Rows mappings;
    for (const auto& row : rows(readFile(observed(folder,"maps.tsv",active))))
    {
        if (row.size()!=2 || row[0]=="pid") continue;
        const auto addresses=row[1].section(' ',0,0);
        bool beginOk=false,endOk=false;
        const auto begin=addresses.section('-',0,0).toULongLong(&beginOk,16);
        const auto end=addresses.section('-',1,1).toULongLong(&endOk,16);
        const auto storage=row[1].indexOf("/dev/shm/");
        if (!beginOk || !endOk || end<=begin || storage<0) continue;
        mappings.append({names.value(row[0],"—"),row[0],row[1].mid(storage),addresses,byteSize(end-begin)});
    }
    fill(mappings_,mappings);
    const auto result=object(readFile(fileIn(folder,"result.json")));
    summary_[1]->setText(result.contains("same_chunk_fanout_samples") ?
                         QString("%1 条 · 整次运行").arg(result["same_chunk_fanout_samples"].toInteger()) :
                         QString("%1 条 · 最近事件").arg(matches.size()));
    const auto system=rows(readFile(observed(folder,"system.tsv",active)));
    summary_[2]->setText("—");
    for (const auto& row : system)
        if (row.size()>1 && row[0]=="dev_shm_used_bytes")
            summary_[2]->setText(byteSize(row[1].toDouble()));
    const auto loanFailures=result.contains("loan_failures") ? result["loan_failures"].toInt() : failures;
    const auto recovers=result.contains("pool_recoveries") ? result["pool_recoveries"].toInt() : recovered;
    message_->setText(QString("申请失败 %1 次 · 恢复借用 %2 次。进程释放的是本地引用；全局归还通过池空闲数和重新借用观测。")
                      .arg(loanFailures).arg(recovers));
}

void TelemetryPanel::showChunk(int row)
{
    if (row < 0 || row >= displayed_.size()) return;
    // Render the selected snapshot only. A live refresh may immediately reorder the table.
    auto* window = new QDialog(this);
    window->setAttribute(Qt::WA_DeleteOnClose);
    setupChunkTimeline(window, displayed_.at(row));
    window->show();
}

void setupChunkTimeline(QDialog* window, const ChunkTrace& sample)
{
    const auto& pub = sample.publish;
    window->setObjectName("chunkDetails");
    window->setWindowTitle(QString("Chunk 收发时间线 · %1 #%2").arg(pub.stream).arg(pub.sequence));
    window->resize(802, 462);
    auto* layout = new QVBoxLayout(window);
    auto* title = new QLabel(QString("%1 #%2    ·    %3 B    ·    共享段 %4    ·    偏移 0x%5")
        .arg(topicName(pub.stream)).arg(pub.sequence).arg(pub.bytes).arg(pub.segment).arg(pub.offset, 0, 16));
    title->setTextFormat(Qt::PlainText);
    title->setTextInteractionFlags(Qt::TextSelectableByMouse);
    title->setProperty("value", true);
    layout->addWidget(title);

    struct Entry { quint64 ns; QString event, node; quint64 pid; QString note; };
    QList<Entry> timeline;
    if (sample.loanNs) timeline.append({sample.loanNs, "loan", pub.node, pub.pid, "借到共享块"});
    timeline.append({pub.ns, "publish", pub.node, pub.pid, "准备交付"});
    if (sample.doneNs) timeline.append({sample.doneNs, "publish_done", pub.node, pub.pid, "发布调用已返回"});
    for (const auto& reader : sample.readers)
    {
        const auto& take = reader.take;
        timeline.append({take.ns, "take", take.node, take.pid, reader.releaseNs ? "取得只读样本" : "未见配对释放"});
        if (reader.releaseNs)
            timeline.append({reader.releaseNs, "release", take.node, take.pid,
                             QString("持有约 %1 µs").arg((reader.releaseNs-take.ns)/1000.0, 0, 'f', 3)});
    }
    std::stable_sort(timeline.begin(), timeline.end(), [](const auto& a, const auto& b) { return a.ns < b.ns; });
    auto* events = table(window, {"距 publish / µs", "事件", "进程", "PID", "观测"});
    events->setObjectName("chunkEvents");
    Rows entries;
    for (const auto& e : timeline)
    {
        const double us = e.ns >= pub.ns ? (e.ns-pub.ns)/1000.0 : -(double(pub.ns-e.ns)/1000.0);
        entries.append({QString::number(us, 'f', 3), e.event, portName(e.node), QString::number(e.pid), e.note});
    }
    fill(events, entries);
    events->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    for (int i=0; i<timeline.size(); ++i)
    {
        events->item(i,0)->setToolTip(QString::number(timeline[i].ns)+" ns");
        events->item(i,0)->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        events->item(i,1)->setForeground(timeline[i].event=="take" ? QColor("#145c93") : QColor("#126074"));
        if (timeline[i].event=="publish")
            for (int column=0; column<events->columnCount(); ++column)
                events->item(i,column)->setBackground(QColor("#dceef3"));
    }
    layout->addWidget(events, 1);
    auto* help = new QLabel("时间来自各进程的单调时钟埋点。悬停首列可看原始纳秒值。"
                            "release 仅代表该进程交还引用，缺少记录也可能是日志窗口截断。");
    help->setWordWrap(true);
    help->setProperty("muted", true);
    layout->addWidget(help);
    auto* close = new QDialogButtonBox(QDialogButtonBox::Close);
    close->button(QDialogButtonBox::Close)->setText("关闭");
    QObject::connect(close, &QDialogButtonBox::rejected, window, &QDialog::close);
    layout->addWidget(close);
}

void TelemetryPanel::resources(const QString& folder,bool active)
{
    const auto usage=rows(readFile(observed(folder,"processes.tsv",active)));
    QHash<QString,double> system;
    for (const auto& row : rows(readFile(observed(folder,"system.tsv",active))))
        if (row.size()>1 && row[0]!="metric") system.insert(row[0],row[1].toDouble());
    const auto number=[&](const QString& key) {return system.value(key,-1);};
    summary_[0]->setText(byteSize(number("dev_shm_used_bytes"))+" / "+byteSize(number("dev_shm_capacity_bytes")));
    summary_[1]->setText(byteSize(number("MemAvailable_kiB")*1024)+" / "+byteSize(number("MemTotal_kiB")*1024));
    Rows names;
    QList<QPair<double,QStringList>> entries;
    qint64 threads=0;
    for (const auto& row : usage)
    {
        if (row.size()!=7 || row[0]=="pid") continue;
        auto state=row[2];
        if (state=="S") state="休眠";
        else if (state=="R") state="可运行";
        else if (state=="D") state="等待 I/O";
        else if (state=="Z") state="已退出";
        const double cpu=row[4].toDouble();
        threads+=row[3].toLongLong();
        entries.append({cpu,{portName(row[1]),row[0],state,cpu<0 ? "—" : QString::number(cpu,'f',1)+"%",
                         row[3],byteSize(row[5].toDouble()*1024),byteSize(row[6].toDouble()*1024)}});
    }
    std::stable_sort(entries.begin(),entries.end(),[](const auto& a,const auto& b){return a.first>b.first;});
    for (const auto& entry : entries) names.append(entry.second);
    fill(primary_,names);
    for (int i=0;i<entries.size();++i)
        bar(this,primary_,i,3,100,std::max(0,int(entries[i].first)),names[i][3]);
    summary_[2]->setText(QString("%1 个 / %2 个").arg(names.size()).arg(threads));
    message_->setText("CPU 以单核为 100%。PSS 按进程分摊共享页；多个进程的 RSS 不宜相加。缺少采样或访问权限时显示 —。");
}
} // namespace console
