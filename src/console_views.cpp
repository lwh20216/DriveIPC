#include "console_views.hpp"
#include "telemetry_table.hpp"
#include "bev_view.hpp"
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
    if (name == "vehicle") return "车辆状态处理";
    if (name == "fusion") return "时空融合与跟踪";
    if (name == "planning") return "离线风险判断";
    if (name == "scene") return "业务汇总订阅";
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
    if (stream == "decision") return "模拟风险";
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
} // namespace

SubscriberPanel::SubscriberPanel(QWidget* parent) : QWidget(parent)
{
    auto* layout=new QVBoxLayout(this);
    layout->setContentsMargins(6,4,6,4);
    auto* heading=new QHBoxLayout;
    clock_=new QLabel("等待业务输出");
    timeline_=new QLabel;
    heading->addWidget(clock_,1);
    heading->addWidget(timeline_);
    layout->addLayout(heading);
    tabs_=new QTabWidget;
    tabs_->setObjectName("viewMode");
    layout->addWidget(tabs_,1);
    QVBoxLayout* overview;
    tabPage(tabs_,"点云俯视",overview);
    overview->setContentsMargins(6,5,6,4);
    auto* columns=new QHBoxLayout;
    overview->addLayout(columns,1);
    auto* left=new QVBoxLayout;
    columns->addLayout(left,3);
    auto* controls=new QHBoxLayout;
    left->addLayout(controls);
    allClusters_=new QCheckBox("跟踪中心");
    allClusters_->setToolTip("白圈仅显示同帧、累计命中至少 3 次的聚类中心");
    controls->addWidget(allClusters_);
    controls->addStretch();
    auto* expand=new QPushButton("放大");
    expand->setObjectName("bevExpand");
    controls->addWidget(expand);
    scene_=new BevView;
    scene_->setObjectName("bevCanvas");
    left->addWidget(scene_,1);
    connect(expand,&QPushButton::clicked,this,[this,left] {
        QDialog dialog(this);
        dialog.setWindowTitle("点云俯视 · 车体坐标");
        auto* large=new QVBoxLayout(&dialog);
        large->addWidget(scene_,1);
        auto* close=new QPushButton("返回  Esc");
        large->addWidget(close,0,Qt::AlignRight);
        connect(close,&QPushButton::clicked,&dialog,&QDialog::reject);
        dialog.setWindowState(Qt::WindowFullScreen);
        dialog.exec();
        left->insertWidget(1,scene_,1);
        scene_->show();
    });
    legend_=new QLabel;
    legend_->setObjectName("bevLegend");
    legend_->setWordWrap(true);
    left->addWidget(legend_);
    auto* cards=new QWidget;
    auto* aside=new QVBoxLayout(cards);
    aside->setContentsMargins(0,0,2,0);
    aside->setSpacing(4);
    thumbnail_=new QLabel("等待视觉结果");
    thumbnail_->setFixedHeight(132);
    thumbnail_->setAlignment(Qt::AlignCenter);
    thumbnail_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    thumbnail_->setProperty("screen",true);
    aside->addWidget(thumbnail_);
    const auto metric=[aside](const QString& title) {
        auto* frame=new QWidget;
        frame->setProperty("card",true);
        auto* row=new QHBoxLayout(frame);
        row->setContentsMargins(8,6,6,6);
        auto* label=new QLabel(title);
        label->setProperty("muted",true);
        label->setMinimumWidth(56);
        row->addWidget(label,0,Qt::AlignTop);
        auto* value=new QLabel("—");
        value->setWordWrap(true);
        row->addWidget(value,1);
        aside->addWidget(frame);
        return value;
    };
    vision_=metric("相机处理");
    cloud_=metric("点云筛选");
    radar_=metric("雷达强度");
    pose_=metric("最新位姿");
    decision_=metric("模拟规则");
    aside->addStretch();
    auto* scroller=new QScrollArea;
    scroller->setWidgetResizable(true);
    scroller->setWidget(cards);
    scroller->setMinimumWidth(180);
    columns->addWidget(scroller,2);
    timing_=new QLabel;
    timing_->setWordWrap(true);
    timing_->setObjectName("bevTiming");
    overview->addWidget(timing_);
    QVBoxLayout* polar;
    tabPage(tabs_,"雷达回波",polar);
    radarView_=new BevView;
    polar->addWidget(radarView_,1);
    radarStatus_=new QLabel;
    radarStatus_->setWordWrap(true);
    polar->addWidget(radarStatus_);
    QVBoxLayout* list;
    tabPage(tabs_,"融合明细",list);
    targetStatus_=new QLabel;
    targetStatus_->setWordWrap(true);
    list->addWidget(targetStatus_);
    targets_=table(this,{"ID","相机类别","前向 / 左向 (m)","纵向估速 (m/s)","回波强度","累计命中"});
    list->addWidget(targets_,1);
    QVBoxLayout* raw;
    tabPage(tabs_,"订阅快照",raw);
    auto* note=new QLabel("scene 的业务结果，含采集时间戳。数组预览已截短，完整快照见 scene.json。");
    note->setWordWrap(true);
    raw->addWidget(note);
    raw_=new QPlainTextEdit;
    raw_->setReadOnly(true);
    raw_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    raw->addWidget(raw_,1);
    connect(allClusters_,&QCheckBox::toggled,this,[this] { display(latest_); });
    connect(tabs_,&QTabWidget::currentChanged,this,[this] { display(latest_); });
    display({});
}

quint64 SubscriberPanel::sourceTime(quint64 stamp) const
{
    // The publisher adds one period per replay loop. Previews use source timestamps.
    return period_ && stamp>=start_ ? start_+(stamp-start_)%period_ : stamp;
}

void SubscriberPanel::refresh(const QString& directory,bool active,quint64 start,quint64 period)
{
    start_=start;
    period_=period;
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
    if (upper==snapshots_.cbegin() || time-(upper-1)->time>500000)
    {
        shownSnapshot_=-1;
        display({});
        timeline_->setText("该时刻无近期订阅快照");
        return;
    }
    selectHistory(int(upper-snapshots_.cbegin())-1);
}

void SubscriberPanel::showRaw() { tabs_->setCurrentIndex(3); }

void SubscriberPanel::display(const QByteArray& row)
{
    latest_=row;
    auto snapshot=object(row);
    auto streams=snapshot["streams"].toObject();
    const auto cloud=streams["cloud"].toObject(),radar=streams["radar_summary"].toObject();
    const auto pose=streams["pose"].toObject(),decision=streams["decision"].toObject();
    const auto tracks=streams["tracks"].toObject(),vision=streams["vision"].toObject();
    const auto cameraTime=quint64(tracks["camera_us"].toInteger());
    sourceStamps_={sourceTime(utc(vision)),sourceTime(utc(cloud)),sourceTime(utc(radar)),sourceTime(utc(pose))};
    clock_->setText(streams.empty() ? "等待读取业务输出" :
        QString("scene · PID %1   %2 / 6 路输出").arg(snapshot["observer_pid"].toInteger()).arg(streams.size()));
    if (tabs_->currentIndex()==3)
    {
        // Do not pretty-print tens of thousands of coordinates every refresh.
        for (const auto& key:streams.keys())
        {
            auto item=streams[key].toObject();
            item.remove("thumbnail");
            for (const auto& field:{"points","objects","history"})
            {
                auto a=item[field].toArray();
                if (a.size()<=5) continue;
                QJsonArray head;
                for (int i=0;i<5;++i) head.append(a[i]);
                item[QString(field)+"_total"]=a.size();
                item[field]=head;
            }
            streams[key]=item;
        }
        snapshot["streams"]=streams;
        const int scroll=raw_->verticalScrollBar()->value();
        raw_->setPlainText(QString::fromUtf8(QJsonDocument(snapshot).toJson()));
        raw_->verticalScrollBar()->setValue(scroll);
        return;
    }
    if (tabs_->currentIndex()==1)
    {
        radarView_->showFrame(streams,true,false);
        radarStatus_->setText(radar["calibrated"].toBool() ?
            QString("Navtech #%1 · UTC %2 µs · %3 个强度峰 · 最近 %4 m · 峰值只表示反射强度")
              .arg(displayValue(radar,"seq"),displayValue(radar,"utc_us"),displayValue(radar,"count"),
                   radar["a"].toDouble(-1)>=0 ? displayValue(radar,"a",2) : "—")
            : "等待标定后的雷达回波");
        return;
    }
    const auto objects=tracks["objects"].toArray();
    if (tabs_->currentIndex()==2)
    {
        targetStatus_->setText(QString("融合帧 #%1 · %2 个点云聚类 · 速度由轨迹估计，类别取自相机关联，未使用标注")
                               .arg(displayValue(tracks,"seq")).arg(objects.size()));
        Rows data;
        for (const auto item:objects)
        {
            const auto target=item.toObject();
            data.append({target["id"].toInt()>0 ? displayValue(target,"id") : "—",
                         target["flags"].toInt() & drive::TRACK_CAMERA ? target["class"].toString() : "—",
                         displayValue(target,"x",1)+" / "+displayValue(target,"y",1),
                         displayValue(target,"vx_mps",1),displayValue(target,"radar_power",2),
                         displayValue(target,"hits")});
        }
        fill(targets_,data);
        return;
    }
    const auto ref=utc(cloud);
    const auto age=[ref](quint64 t) {
        return t && ref ? QString::number((qint64(t)-qint64(ref))/1000.,'f',1)+" ms" : QString("—");
    };
    scene_->showFrame(streams,false,allClusters_->isChecked());
    legend_->setText(cloud.isEmpty() ? "等待点云 · 颜色表示高度" :
        cloud["point_format"]!="xyzi" ? "旧快照未保存实测点，请重新回放" :
        QString("高度分色 · 青线为历史轨迹%1%2")
        .arg(scene_->radarAligned() ? " · 红点为雷达峰" : "")
        .arg(allClusters_->isChecked() ? " · 白圈为聚类中心" : ""));
    const bool same=ref && utc(tracks)==ref && cloud["seq"]==tracks["seq"];
    timing_->setText(QString("LiDAR #%1  ·  相机 %2  ·  雷达 %3  ·  位姿%4%5")
        .arg(displayValue(cloud,"seq"),same && cameraTime && cameraTime==utc(vision) ? age(cameraTime) : "未对齐",
             scene_->radarAligned() ? age(utc(radar)) : "未叠加",
             same && tracks["pose_valid"].toBool() ? "有效" : "未对齐",
             tracks["flags"].toInt() & drive::SYNC_DEADLINE ? " · 等待超时" : ""));
    timing_->setToolTip(QString("点云时间 %1 µs · 雷达与相机相对点云的采集时差 · 上次 BEV 绘制 %2 ms")
                        .arg(ref).arg(scene_->lastPaintNs()/1e6,0,'f',2));
    vision_->setText(vision.empty() ? "等待相机" :
        QString("#%1 · %2").arg(displayValue(vision,"seq"),
            vision["model"].isString() ? QString("NanoDet · %1 框").arg(displayValue(vision,"count")) : "灰度预览"));
    cloud_->setText(cloud.empty() ? "等待点云" :
        QString("有效 %1 / %2\n抽样 %3 · 非地面 %4 · 聚类 %5")
            .arg(displayValue(cloud,"valid_points"),displayValue(cloud,"b")).arg(cloud["points"].toArray().size())
            .arg(displayValue(cloud,"count")).arg(cloud["obstacles"].toArray().size()));
    radar_->setText(radar.empty() ? "等待雷达" : !radar["calibrated"].toBool() ? "缺少外参" :
        QString("#%1 · %2 峰 · %3").arg(displayValue(radar,"seq"),displayValue(radar,"count"),
             scene_->radarAligned() ? "已配准" : "单独显示"));
    pose_->setText(pose.empty() ? "等待状态" :
        QString("%1 km/h · 航向 %2°\nX %3 · Y %4 m\n累计 %5 m").arg(pose["speed"].toDouble()*3.6,0,'f',1)
        .arg(pose["yaw"].toDouble()*180/3.141592653589793,0,'f',1)
        .arg(displayValue(pose,"x",1),displayValue(pose,"y",1),displayValue(pose,"distance_m",1)));
    const auto code=decision["count"].toInt();
    decision_->setText(!same || ref!=utc(decision) || decision["seq"]!=tracks["seq"] ? "等待同帧结果" :
        !code ? "位姿缺失，未评估" : code==2 ? QString("近距提示 · #%1").arg(displayValue(decision,"track_id")) :
        "未触发近距提示");
    const auto thumb=vision["thumbnail"].toObject();
    const auto w=thumb["w"].toInt(),h=thumb["h"].toInt();
    const auto gray=QByteArray::fromHex(thumb["gray_hex"].toString().toLatin1());
    if (w>0 && w<=320 && h>0 && h<=240 && gray.size()==w*h)
    {
        QImage image(reinterpret_cast<const uchar*>(gray.constData()),w,h,w,QImage::Format_Grayscale8);
        auto bitmap=QPixmap::fromImage(image).scaled(210,132,Qt::KeepAspectRatio,Qt::SmoothTransformation);
        QPainter painter(&bitmap);
        painter.setPen(QPen(QColor("#4ffbd9"),1.3));
        const auto sx=bitmap.width()/std::max(1.,vision["image_w"].toDouble());
        const auto sy=bitmap.height()/std::max(1.,vision["image_h"].toDouble());
        for (const auto value:vision["detections"].toArray())
        {
            const auto box=value.toObject();
            painter.drawRect(QRectF(QPointF(box["left"].toDouble()*sx,box["top"].toDouble()*sy),
                                    QPointF(box["right"].toDouble()*sx,box["bottom"].toDouble()*sy)));
        }
        painter.end();
        thumbnail_->setPixmap(bitmap);
    }
    else thumbnail_->setText("等待视觉结果");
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
    if (!pub.crc.isEmpty())
        title->setText(title->text()+QString("    ·    CRC32 %1").arg(pub.crc.toUInt(),8,16,QChar('0')));
    title->setTextFormat(Qt::PlainText);
    title->setTextInteractionFlags(Qt::TextSelectableByMouse);
    title->setProperty("value", true);
    layout->addWidget(title);

    struct Entry { quint64 ns; QString event, node; quint64 pid; QString note; };
    QList<Entry> timeline;
    if (sample.loanNs) timeline.append({sample.loanNs, "loan", pub.node, pub.pid, "借到共享块"});
    timeline.append({pub.ns, "publish", pub.node, pub.pid, "准备交付"});
    if (sample.doneNs) timeline.append({sample.doneNs, "publish_done", pub.node, pub.pid, "本帧发布返回，非进程退出"});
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
