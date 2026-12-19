#include "console_views.hpp"
#include "telemetry_table.hpp"
#include "bev_view.hpp"
#include "vision_view.hpp"
#include <QSplitter>
#include <QShortcut>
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
#include <QSpinBox>
#include "route_view.hpp"
#include "monitor_charts.hpp"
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
    out->setContentsMargins(5,5,5,5);
    tabs->addTab(panel,name);
    return panel;
}

QTableWidget* table(QWidget* parent, const QStringList& fields)
{
    auto* output = new QTableWidget(parent);
    output->setColumnCount(fields.size());
    output->setHorizontalHeaderLabels(fields);
    output->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    output->horizontalHeader()->setStretchLastSection(true);
    output->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    output->setWordWrap(false);
    output->verticalHeader()->hide();
    output->setAlternatingRowColors(true);
    output->setSelectionBehavior(QAbstractItemView::SelectRows);
    output->setEditTriggers(QAbstractItemView::NoEditTriggers);
    output->verticalHeader()->setDefaultSectionSize(25);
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
            if (item->text()!=data[i][j])
            {
                item->setText(data[i][j]);
                item->setToolTip(data[i][j]);
            }
        }
    table->verticalScrollBar()->setValue(point);
}

QLabel* card(QVBoxLayout* parent, const QString& title)
{
    auto* frame = new QWidget;
    frame->setProperty("card",true);
    auto* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(8,6,8,7);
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
    clock_->setObjectName("sceneStatus");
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
    auto* controls=new QHBoxLayout;
    controls->setSpacing(4);
    overview->addLayout(controls);
    scene_=new BevView;
    scene_->setObjectName("bevCanvas");
    large_=new QDialog(this);
    large_->setWindowTitle("点云俯视 · Esc 返回");
    auto* canvas=new QVBoxLayout(large_);
    canvas->setContentsMargins(6,6,6,6);
    auto* expandedBar=new QHBoxLayout;
    expandedBar->setSpacing(4);
    canvas->addLayout(expandedBar);
    expanded_=new BevView;
    canvas->addWidget(expanded_,1);
    const QStringList names{"点云","聚类框","融合目标","速度矢量","雷达峰值","历史轨迹","相机 FOV"};
    std::array<QPushButton*,BevView::LayerCount> mainLayers{},largeLayers{};
    for (int i=0;i<BevView::LayerCount;++i)
    {
        auto makeLayer=[&](QHBoxLayout* bar){
            auto* toggle=new QPushButton(names[i]);
            toggle->setToolTip("显示或隐藏"+names[i]);
            toggle->setProperty("layer",true);
            toggle->setCheckable(true);
            toggle->setChecked(i!=BevView::Clusters);
            bar->addWidget(toggle);
            return toggle;
        };
        mainLayers[i]=makeLayer(controls);
        largeLayers[i]=makeLayer(expandedBar);
    }
    for (int i=0;i<BevView::LayerCount;++i)
    {
        auto syncLayer=[this,i](bool on,QPushButton* partner){
            {
                const QSignalBlocker block(partner);
                partner->setChecked(on);
            }
            for (auto* view:{scene_,expanded_}) view->setLayer(BevView::Layer(i),on);
        };
        connect(mainLayers[i],&QPushButton::toggled,this,[syncLayer,partner=largeLayers[i]](bool on){ syncLayer(on,partner); });
        connect(largeLayers[i],&QPushButton::toggled,this,[syncLayer,partner=mainLayers[i]](bool on){ syncLayer(on,partner); });
    }
    controls->addStretch();
    auto* settings=new QHBoxLayout;
    overview->addLayout(settings);
    auto* range=new QComboBox;
    range->setObjectName("bevRange");
    auto* expandedRange=new QComboBox;
    expandedRange->setObjectName("expandedRange");
    for (auto* combo:{range,expandedRange})
    {
        for (int m:{30,60,100}) combo->addItem(QString("%1 m").arg(m),m);
        combo->setCurrentIndex(1);
        combo->setToolTip("前向显示范围，放大范围不会增加传感器覆盖");
    }
    settings->addWidget(range);
    expandedBar->addWidget(expandedRange);
    auto* mode=new QComboBox;
    mode->addItems({"高度","反射强度"});
    auto* expandedMode=new QComboBox;
    expandedMode->addItems({"高度","反射强度"});
    settings->addWidget(mode);
    expandedBar->addWidget(expandedMode);
    auto syncMode=[this](int i,QComboBox* partner){
        {
            const QSignalBlocker block(partner);
            partner->setCurrentIndex(i);
        }
        for (auto* view:{scene_,expanded_}) view->setIntensity(i==1);
    };
    connect(mode,&QComboBox::currentIndexChanged,this,[syncMode,expandedMode](int i){ syncMode(i,expandedMode); });
    connect(expandedMode,&QComboBox::currentIndexChanged,this,[syncMode,mode](int i){ syncMode(i,mode); });
    auto* reset=new QPushButton("复位");
    settings->addWidget(reset);
    auto* expandedReset=new QPushButton("复位");
    expandedBar->addWidget(expandedReset);
    const auto home=[this,range] {
        for (auto* view:{scene_,expanded_}) view->resetView(range->currentData().toInt());
    };
    auto syncRange=[this](QComboBox* source,QComboBox* partner){
        {
            const QSignalBlocker block(partner);
            partner->setCurrentIndex(source->currentIndex());
        }
        const int m=source->currentData().toInt();
        for (auto* view:{scene_,expanded_}) view->resetView(m);
    };
    connect(reset,&QPushButton::clicked,this,home);
    connect(expandedReset,&QPushButton::clicked,this,[this,expandedRange]{
        expanded_->resetView(expandedRange->currentData().toInt());
    });
    connect(range,&QComboBox::currentIndexChanged,this,[syncRange,range,expandedRange]{ syncRange(range,expandedRange); });
    connect(expandedRange,&QComboBox::currentIndexChanged,this,[syncRange,expandedRange,range]{ syncRange(expandedRange,range); });
    expandedBar->addStretch();
    auto* back=new QPushButton("返回   Esc");
    expandedBar->addWidget(back);
    connect(back,&QPushButton::clicked,large_,&QDialog::close);
    settings->addStretch();
    auto* focus=new QPushButton("视觉优先");
    focus->setCheckable(true);
    settings->addWidget(focus);
    auto* expand=new QPushButton("全屏 BEV");
    expand->setObjectName("bevExpand");
    settings->addWidget(expand);
    connect(expand,&QPushButton::clicked,this,[this] {
        expanded_->showFrame(latest_["streams"].toObject());
        large_->showFullScreen();
        large_->raise();
    });
    auto* split=new QSplitter(Qt::Vertical);
    split->setChildrenCollapsible(false);
    split->setHandleWidth(6);
    overview->addWidget(split,1);
    split->addWidget(scene_);
    auto* detail=new QWidget;
    auto* bottom=new QHBoxLayout(detail);
    bottom->setContentsMargins(0,0,0,0);
    thumbnail_=new VisionView;
    bottom->addWidget(thumbnail_,3);
    auto* metrics=new QWidget;
    auto* grid=new QGridLayout(metrics);
    grid->setContentsMargins(0,0,0,0);
    grid->setSpacing(4);
    bottom->addWidget(metrics,2);
    const auto metric=[grid](int i,const QString& title) {
        auto* frame=new QWidget;
        frame->setProperty("card",true);
        auto* row=new QHBoxLayout(frame);
        row->setContentsMargins(8,4,8,4);
        auto* label=new QLabel(title);
        label->setProperty("muted",true);
        row->addWidget(label);
        auto* value=new QLabel("—");
        value->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
        value->setProperty("value",true);
        row->addWidget(value,1);
        grid->addWidget(frame,i,0);
        return value;
    };
    vision_=metric(0,"视觉");
    cloud_=metric(1,"点云");
    radar_=metric(2,"雷达");
    pose_=metric(3,"位姿");
    decision_=metric(4,"模拟规则");
    split->addWidget(detail);
    split->setSizes({350,255});
    connect(focus,&QPushButton::toggled,this,[scene=scene_,metrics,focus](bool enabled) {
        scene->setHidden(enabled);
        metrics->setHidden(enabled);
        focus->setText(enabled ? "双视图" : "视觉优先");
    });
    legend_=new QLabel;
    legend_->setObjectName("bevLegend");
    legend_->setProperty("muted",true);
    legend_->setWordWrap(true);
    overview->addWidget(legend_);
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
    connect(tabs_,&QTabWidget::currentChanged,this,[this] { render(); });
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
        stamp_={};
        large_->hide();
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
        QFile file(fileIn(directory,"scene.json"));
        if (file.open(QIODevice::ReadOnly))
        {
            if (stamp_.changed(file)) display(file.readAll());
        }
        else if (!latest_.isEmpty()) { stamp_={}; display({}); }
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
        if (shownSnapshot_!=-1 || !latest_.empty()) display({});
        shownSnapshot_=-1;
        timeline_->setText("该时刻无近期订阅快照");
        return;
    }
    selectHistory(int(upper-snapshots_.cbegin())-1);
}

void SubscriberPanel::showRaw() { tabs_->setCurrentIndex(3); }

void SubscriberPanel::display(const QByteArray& row)
{
    latest_=object(row);
    render();
}

void SubscriberPanel::render()
{
    const auto streams=latest_.value("streams").toObject();
    const auto cloud=streams["cloud"].toObject(),radar=streams["radar_summary"].toObject();
    const auto pose=streams["pose"].toObject(),decision=streams["decision"].toObject();
    const auto tracks=streams["tracks"].toObject(),vision=streams["vision"].toObject();
    const auto cameraTime=quint64(tracks["camera_us"].toInteger());
    sourceStamps_={sourceTime(utc(vision)),sourceTime(utc(cloud)),sourceTime(utc(radar)),sourceTime(utc(pose))};
    const auto pid=latest_.value("observer_pid").toInteger();
    const auto count=std::count_if(streams.begin(),streams.end(),[](const QJsonValue& entry) {
        return entry.isObject() && !entry.toObject().isEmpty();
    });
    clock_->setText(!count ? "等待读取业务输出" :
        QString("scene%1   %2 / 6 路输出").arg(pid>0 ? " · PID "+QString::number(pid) : "").arg(count));
    if (large_->isVisible()) expanded_->showFrame(streams);
    if (tabs_->currentIndex()==3)
    {
        auto snapshot=latest_;
        QJsonObject compact;
        // Do not pretty-print tens of thousands of coordinates every refresh.
        for (const auto& key:streams.keys())
        {
            auto item=streams[key].toObject();
            item.remove("thumbnail");
            item.remove("points_f32le");
            for (const auto& field:{"points","objects","history","obstacles"})
            {
                auto a=item.value(field).toArray();
                if (a.size()<=5) continue;
                QJsonArray head;
                for (int i=0;i<5;++i) head.append(a[i]);
                item[QString(field)+"_total"]=a.size();
                item[field]=head;
            }
            compact[key]=item;
        }
        snapshot["streams"]=compact;
        const int scroll=raw_->verticalScrollBar()->value();
        raw_->setPlainText(QString::fromUtf8(QJsonDocument(snapshot).toJson()));
        raw_->verticalScrollBar()->setValue(scroll);
        return;
    }
    if (tabs_->currentIndex()==1)
    {
        radarView_->showFrame(streams,true);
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
    scene_->showFrame(streams);
    legend_->setText(cloud.isEmpty() ? "等待点云 · 可拖动中间分隔条调节画面" :
        cloud["point_format"]!="xyzi" ? "旧快照未保存实测点，请重新回放" :
        QString("青框 相机  ·  绿框 相机+雷达  ·  紫框 雷达  ·  灰框 聚类%1%2")
            .arg(scene_->radarAligned() ? "  ·  红点 强度峰" : "")
            .arg(scene_->hasFov() ? "" : "  ·  无视场数据"));
    const bool same=ref && utc(tracks)==ref && cloud["seq"]==tracks["seq"];
    timing_->setText(QString("LiDAR #%1  ·  相机 %2  ·  雷达 %3  ·  位姿%4%5")
        .arg(displayValue(cloud,"seq"),same && cameraTime && cameraTime==utc(vision) ? age(cameraTime) : "未对齐",
             scene_->radarAligned() ? age(utc(radar)) : "未叠加",
             same && tracks["pose_valid"].toBool() ? "有效" : "未对齐",
             tracks["flags"].toInt() & drive::SYNC_DEADLINE ? " · 等待超时" : ""));
    timing_->setToolTip(QString("点云时间 %1 µs · 雷达与相机相对点云的采集时差 · 上次 BEV 绘制 %2 ms")
                        .arg(ref).arg(scene_->lastPaintNs()/1e6,0,'f',2));
    vision_->setText(vision.empty() ? "—" : vision["model"].isString() ?
        QString("NanoDet   %1 框").arg(displayValue(vision,"count")) : "仅预览");
    vision_->setToolTip(QString("相机 #%1 · %2\n绿色标签为同帧相机关联，距离为点云簇中心到车体原点的水平距离")
        .arg(displayValue(vision,"seq"),vision["thumbnail"].toObject().contains("gray_hex") ? "旧版灰度" : "RGB JPEG"));
    cloud_->setText(cloud.empty() ? "—" : QString("%1 点   %2 簇")
        .arg(displayValue(cloud,"valid_points")).arg(cloud["obstacles"].toArray().size()));
    cloud_->setToolTip(QString("共 %1 点，非地面 %2，显示抽样 %3")
        .arg(displayValue(cloud,"b"),displayValue(cloud,"count")).arg(cloud["point_count"].toInt(cloud["points"].toArray().size())));
    radar_->setText(radar.empty() ? "—" : !radar["calibrated"].toBool() ? "缺少外参" :
        QString("%1 峰   %2").arg(displayValue(radar,"count"),scene_->radarAligned() ? "已配准" : "独立"));
    pose_->setText(!pose["speed"].isDouble() ? "—" : QString("%1 km/h").arg(pose["speed"].toDouble()*3.6,0,'f',1));
    pose_->setToolTip(QString("航向 %1° · X %2 · Y %3 m · 累计 %4 m")
        .arg(pose["yaw"].isDouble() ? QString::number(pose["yaw"].toDouble()*180/3.141592653589793,'f',1) : "—")
        .arg(displayValue(pose,"x",1),displayValue(pose,"y",1),displayValue(pose,"distance_m",1)));
    const auto code=decision["count"].toInt();
    const bool evaluated=same && ref==utc(decision) && decision["seq"]==tracks["seq"];
    decision_->setText(!evaluated ? "等待同帧" : !code ? "未评估" :
        code==2 ? QString("近距提示 #%1").arg(displayValue(decision,"track_id")) : "未触发");
    const QString style=evaluated && code==2 ? "color:#ff957b" : "";
    if (decision_->styleSheet()!=style) decision_->setStyleSheet(style);
    thumbnail_->showFrame(vision,same ? tracks : QJsonObject{});
}

namespace
{
QString appKey(QString runtime)
{
    if (runtime.startsWith("drv-") && runtime.lastIndexOf('-')>=4)
        return runtime.mid(4,runtime.lastIndexOf('-')-4);
    return runtime;
}

} // namespace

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
        headers={"主题","取样端","帧/s","载荷/s","累计帧"};
        files_={{"RouDi 端口","ports.tsv"},{"订阅队列","queues.tsv"},{"服务发现","discovery.tsv"},
                {"RouDi 吞吐","throughput.tsv"},{"应用取样","@traces"}};
    }
    else if (page_==Page::Memory)
    {
        names={"内存池","多读者匹配","共享内存用量"};
        headers={"组","块大小","使用率","已用 / 总量","峰值","最低空闲"};
        files_={{"池快照","pools.tsv"},{"池历史","pool-history.tsv"},{"共享内存映射","maps.tsv"},{"Chunk 事件","@traces"}};
    }
    else
    {
        names={"/dev/shm 使用量","可用系统内存","采集进程 / 线程"};
        headers={"进程","PID","状态","CPU %","线程","RSS","PSS"};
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
        summary->addWidget(route_,3);
        detail_=new QLabel;
        detail_->setWordWrap(true);
        detail_->setObjectName("routeDetails");
        detail_->setMinimumHeight(40);
        summary->addWidget(detail_);
        route_->selected=[this](QString key) {
            focus_=key;
            topology(folder_,active_);
        };
    }
    if (page_==Page::Resources)
    {
        trends_=new Trends;
        summary->addWidget(trends_);
    }
    primary_=table(this,headers);
    summary->addWidget(primary_,page_==Page::Topology ? 2 : 1);
    if (page_==Page::Topology)
    {
        primary_->setObjectName("routeTable");
        primary_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        connect(primary_,&QTableWidget::currentCellChanged,this,[this](int row) {
            if (auto* item=primary_->item(row,0)) route_->selected("@"+item->data(Qt::UserRole).toString());
        });
    }
    else
    {
        const int col=page_==Page::Memory ? 2 : 3;
        primary_->setItemDelegateForColumn(col,new UsageBar(primary_));
        primary_->horizontalHeader()->setMinimumSectionSize(44);
        primary_->horizontalHeader()->setStretchLastSection(false);
        primary_->horizontalHeader()->setSectionResizeMode(col,QHeaderView::Stretch);
    }
    if (page_==Page::Memory)
    {
        auto* details=new QTabWidget;
        QVBoxLayout *sampleLayout,*mappingLayout;
        tabPage(details,"同一 Chunk 的收发记录",sampleLayout);
        tabPage(details,"进程共享内存映射",mappingLayout);
        secondary_=table(this,{"样本","段 / 偏移","取样进程","已释放"});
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
        connect(recent_, &QPushButton::clicked, this, [this] { showChunk(0); });
        auto* pages=new QHBoxLayout;
        sampleLayout->addLayout(pages);
        pages->addWidget(filter_);
        pages->addWidget(recent_);
        pages->addStretch();
        chunkPage_=new QSpinBox;
        chunkPage_->setObjectName("chunkPage");
        chunkPage_->setPrefix("页 ");
        chunkPage_->setRange(1,1);
        pages->addWidget(chunkPage_);
        detail_=new QLabel;
        detail_->setWordWrap(true);
        sampleLayout->addWidget(detail_);
        connect(chunkPage_,&QSpinBox::valueChanged,this,[this]{ memory(folder_,active_); });
        secondary_->setObjectName("chunkTable");
        secondary_->horizontalHeader()->setStretchLastSection(true);
        sampleLayout->addWidget(secondary_);
        connect(filter_, &QComboBox::currentIndexChanged, this, [this] {
            const QSignalBlocker block(chunkPage_);
            chunkPage_->setValue(1);
            memory(folder_, active_);
        });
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
    if (folder_!=folder)
    {
        focus_.clear();
        if (chunkPage_) { const QSignalBlocker block(chunkPage_); chunkPage_->setValue(1); }
    }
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
    QMap<QString,Route> routes;
    int publishers=0,subscribers=0;
    for (const auto& line:rows(readFile(observed(folder,"ports.tsv",active))))
    {
        if (line.size()!=5 || (line[0]!="PUB" && line[0]!="SUB")) continue;
        auto& route=routes[line[4]];
        const auto node=appKey(line[2]);
        route.ports<<line[0]+" "+line[1]+"  "+line[2];
        if (line[0]=="PUB") { route.pubs<<node; route.publishers[node]=line[1]; ++publishers; }
        else { route.subs<<node; route.subscribers[node]=line[1]; ++subscribers; }
    }
    traces_.refresh(folder);
    const auto& trace=traces_.events();
    quint64 last=0;
    for (const auto& e:trace)
        if (e.type=="publish") last=std::max(last,e.ns);
    const bool paused=active && !folder.isEmpty() && readFile(fileIn(folder,"playback.tsv")).split('\t').value(3)=="1";
    const auto right=active && !paused ? drive::ns() : last;
    const auto left=right>1000000000ULL ? right-1000000000ULL : 0;
    for (const auto& e:trace)
    {
        auto route=routes.find(e.stream);
        if (route==routes.end() || e.ns<left || (active && !paused && e.ns>right)) continue;
        if (e.type=="take") route->observed.insert(e.node);
        if (e.type=="publish") { route->bytes+=e.bytes; ++route->packets; }
    }
    for (const auto& match:traces_.fanout())
    {
        auto route=routes.find(match.publish.stream);
        if (route==routes.end() || match.publish.ns<left || match.publish.crc.isEmpty()) continue;
        for (const auto& r:match.readers) route->matched.insert(r.take.node);
    }
    const auto totals=active || folder.isEmpty() ? QJsonObject{} :
        object(readFile(fileIn(folder,"result.json")))["published"].toObject();
    Rows result;
    QStringList keys,links,ports;
    for (auto it=routes.cbegin();it!=routes.cend();++it)
    {
        const auto& r=it.value();
        keys<<it.key();
        int takes=0;
        for (const auto& node:r.subs) takes+=r.observed.contains(node);
        result.append({topicName(it.key()),QString("%1 / %2").arg(takes).arg(r.subs.size()),
            last ? QString::number(r.packets) : "—", last ? byteSize(r.bytes) : "—",
            totals.contains(it.key()) ? QString::number(totals[it.key()].toInteger()) : traces_.published(it.key())});
        if (focus_=="@"+it.key() || r.pubs.contains(focus_) || r.subs.contains(focus_))
        {
            ports+=r.ports;
            if (focus_.startsWith('@'))
            {
                QStringList pub,sub;
                for (const auto& node:r.pubs) pub<<node+" #"+r.publishers.value(node);
                for (const auto& node:r.subs) sub<<node+" #"+r.subscribers.value(node);
                links<<pub.join(" / ")+"  →  "+it.key()+"  →  "+sub.join(" / ");
            }
            else
            {
                const bool sending=r.pubs.contains(focus_);
                links<<(sending ? "发 #" : "收 #")+(sending ? r.publishers : r.subscribers).value(focus_)+
                    " "+it.key()+QString(" %1 Hz").arg(r.packets);
            }
        }
    }
    const QSignalBlocker block(primary_);
    fill(primary_,result);
    for (int i=0;i<keys.size();++i)
    {
        auto* cell=primary_->item(i,0);
        cell->setData(Qt::UserRole,keys[i]);
        cell->setToolTip(routes[keys[i]].ports.join('\n'));
    }
    const int selected=focus_.startsWith('@') ? keys.indexOf(focus_.mid(1)) : -1;
    if (primary_->currentRow()!=selected)
    {
        primary_->clearSelection();
        primary_->setCurrentCell(selected,0);
    }
    route_->setRoutes(routes,focus_);
    detail_->setText(links.empty() ? "点击进程或主题查看收发关系，悬停查看端口 ID 和运行时名称。"
        : (focus_.startsWith('@') ? "" : focus_+"   ·   ")+links.join("   "));
    detail_->setToolTip(ports.join('\n'));
    summary_[0]->setText(QString::number(routes.size()));
    summary_[1]->setText(QString::number(publishers));
    summary_[2]->setText(QString::number(subscribers));
    message_->setText(QString("%1  ·  蓝线 发布 / take   绿线 同块匹配   虚线 未观测")
        .arg(paused ? "暂停前 1 s" : active ? "最近 1 s" : "最后发布窗口 1 s"));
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
        pools.append({row[1],byteSize(row[2].toDouble()),total>0 ? QString::number(used*100./total,'f',1)+"%" : "—",
            QString("%1 / %2").arg(used).arg(total),QString::number(total-row[5].toInt()),row[5]});
    }
    fill(primary_,pools);
    for (int i=0;i<ranges.size();++i)
    {
        auto* cell=primary_->item(i,2);
        const double total=std::max(1,ranges[i].second);
        cell->setData(Qt::UserRole,ranges[i].first/total);
        cell->setData(Qt::UserRole+1,pools[i][4].toDouble()/total);
    }
    summary_[0]->setText(QString::number(pools.size()));

    traces_.refresh(folder);
    int failures=0,recovered=0,waits=0;
    for (const auto& row : traces_.events())
    {
        waits += row.type=="loan_wait_ns";
        failures += row.type=="loan_failed";
        recovered += row.type=="recovered";
    }
    const auto& matches=traces_.fanout();
    const QString stream=filter_->currentData().toString();
    Rows evidence;
    displayed_.clear();
    constexpr int pageSize=64;
    const int count=std::count_if(matches.cbegin(),matches.cend(),[&](const ChunkTrace& sample){
        return stream.isEmpty() || sample.publish.stream==stream;
    });
    const QSignalBlocker block(chunkPage_);
    chunkPage_->setMaximum(std::max(1,(count+pageSize-1)/pageSize));
    chunkPage_->setSuffix(" / "+QString::number(chunkPage_->maximum()));
    detail_->setText(QString("近期匹配 %1 条 · 双击一行查看时间线").arg(count));
    int skip=(chunkPage_->value()-1)*pageSize;
    for (const auto& sample : matches)
    {
        const auto& pub=sample.publish;
        if (!stream.isEmpty() && pub.stream!=stream) continue;
        if (skip>0) { --skip; continue; }
        QStringList names;
        int releases=0;
        for (const auto& reader : sample.readers)
        {
            names.append(reader.take.node);
            releases += reader.releaseNs!=0;
        }
        names.sort();
        evidence.append({topicName(pub.stream)+" #"+QString::number(pub.sequence),
                         QString("%1 / 0x%2").arg(pub.segment).arg(pub.offset,0,16),
                         names.join(", "),
                         QString("%1 / %2").arg(releases).arg(names.size())});
        displayed_.append(sample);
        if (evidence.size()==pageSize) break;
    }
    fill(secondary_,evidence);
    for (int i=0;i<displayed_.size();++i)
        secondary_->item(i,2)->setToolTip(displayed_[i].publish.node+" → "+evidence[i][2]);
    recent_->setEnabled(!evidence.isEmpty());
    recent_->setText(evidence.isEmpty() ? "暂无记录" : "本页首条时间线");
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
    const auto result=folder.isEmpty() ? QJsonObject{} : object(readFile(fileIn(folder,"result.json")));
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
    const auto delayed=!result.isEmpty() && !result.contains("loan_waits") ? QString("—") :
        QString::number(result.contains("loan_waits") ? result["loan_waits"].toInt() : waits);
    message_->setText(QString("%1 · 等待 %2 · 失败 %3 · 恢复 %4 · 黄线为使用峰值")
                      .arg(result.isEmpty() ? "近期借块" : "运行借块").arg(delayed).arg(loanFailures).arg(recovers));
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
    window->resize(960, 640);
    auto* layout = new QVBoxLayout(window);
    auto* title = new QLabel(QString("%1 #%2    ·    %3 B    ·    共享段 %4    ·    偏移 0x%5")
        .arg(topicName(pub.stream)).arg(pub.sequence).arg(pub.bytes).arg(pub.segment).arg(pub.offset, 0, 16));
    if (!pub.crc.isEmpty())
        title->setText(title->text()+QString("    ·    CRC32 %1").arg(pub.crc.toUInt(),8,16,QChar('0')));
    title->setTextFormat(Qt::PlainText);
    title->setTextInteractionFlags(Qt::TextSelectableByMouse);
    title->setProperty("value", true);
    layout->addWidget(title);
    layout->addWidget(new ChunkChart(sample));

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
        events->item(i,1)->setForeground(timeline[i].event=="take" ? QColor("#6fd8ff") : QColor("#65debd"));
        if (timeline[i].event=="publish")
            for (int column=0; column<events->columnCount(); ++column)
                events->item(i,column)->setBackground(QColor("#24415b"));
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
    traces_.refresh(folder);
    trends_->refresh(folder,traces_.events());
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
        primary_->item(i,3)->setData(Qt::UserRole,std::max(0.,entries[i].first/100));
    summary_[2]->setText(QString("%1 个 / %2 个").arg(names.size()).arg(threads));
    message_->setText("CPU 以单核为 100%。PSS 按进程分摊共享页；多个进程的 RSS 不宜相加。缺少采样或访问权限时显示 —。");
}
} // namespace console
