#include "console_views.hpp"
#include "telemetry_table.hpp"
#include "bev_view.hpp"
#include "vision_view.hpp"
#include <QSplitter>
#include "drive/scene.hpp"
#include "drive/fusion.hpp"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QHeaderView>
#include <QJsonDocument>
#include <QPainter>
#include <QPlainTextEdit>
#include <QSpinBox>
#include "route_view.hpp"
#include "monitor_charts.hpp"
#include <QPushButton>
#include <QScrollBar>
#include <QScrollArea>
#include <QFileInfo>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QTableWidget>
#include <algorithm>
#include <cmath>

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
    static const QHash<QString,QString> names{
        {"vision","视觉处理"}, {"cloud","点云处理"}, {"radar","毫米波处理"},
        {"vehicle","车辆状态处理"}, {"fusion","时空融合与跟踪"}, {"planning","离线风险判断"},
        {"scene","业务汇总订阅"}, {"record","录制"}, {"monitor","监控"},
        {"inspect","内省采集"}, {"roudi","RouDi"}, {"fast","快速订阅者"},
        {"slow","慢速订阅者"},
    };
    if (name.startsWith("dynamic")) return "动态订阅者 " + name.section('-',1);
    return names.value(name,name);
}
QString topicName(const QString& stream)
{
    static const QHash<QString,QString> names{
        {"camera","相机"}, {"lidar","激光雷达"}, {"radar","毫米波雷达"},
        {"state","车辆状态"}, {"vision","视觉结果"}, {"cloud","点云结果"},
        {"radar_summary","雷达结果"}, {"pose","定位结果"}, {"tracks","融合目标"},
        {"decision","模拟风险"}, {"stress","压力测试"},
    };
    return names.value(stream,stream);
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

QLabel* paragraph(QBoxLayout* parent,const QString& text)
{
    auto* label=add(parent,new QLabel(text));
    label->setWordWrap(true);
    return label;
}

QVBoxLayout* tabPage(QTabWidget* tabs,const QString& name)
{
    auto* panel=new QWidget(tabs);
    auto* out = new QVBoxLayout(panel);
    out->setContentsMargins(5,5,5,5);
    tabs->addTab(panel,name);
    return out;
}

void configureTable(QTableView* view)
{
    view->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    view->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    view->setWordWrap(false);
    view->verticalHeader()->hide();
    view->setAlternatingRowColors(true);
    view->setSelectionBehavior(QAbstractItemView::SelectRows);
    view->setEditTriggers(QAbstractItemView::NoEditTriggers);
    view->verticalHeader()->setDefaultSectionSize(25);
}

namespace
{
QTableWidget* table(QWidget* parent, const QStringList& fields)
{
    auto* output=new QTableWidget(0,fields.size(),parent);
    output->setHorizontalHeaderLabels(fields);
    output->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    output->horizontalHeader()->setStretchLastSection(true);
    configureTable(output);
    return output;
}

void fill(QTableWidget* table, const Rows& data)
{
    if (table->rowCount()!=data.size()) table->setRowCount(data.size());
    for (int i=0;i<data.size();++i)
        for (int j=0;j<table->columnCount() && j<data[i].size();++j)
        {
            auto* item = table->item(i,j);
            if (!item)
            {
                item = new QTableWidgetItem(data[i][j]);
                item->setToolTip(data[i][j]);
                table->setItem(i,j,item);
            }
            else if (item->text()!=data[i][j])
            {
                item->setText(data[i][j]);
                item->setToolTip(data[i][j]);
            }
        }
}

QLabel* card(QBoxLayout* parent,const QString& title,bool compact=false)
{
    auto* frame=add(parent,new QWidget,1);
    frame->setProperty("card",true);
    auto* layout=new QBoxLayout(compact ? QBoxLayout::LeftToRight : QBoxLayout::TopToBottom,frame);
    layout->setContentsMargins(8,4,8,4);
    auto* heading=add(layout,new QLabel(title));
    heading->setProperty("muted",true);
    auto* line=add(layout,new QLabel("—"),1);
    line->setWordWrap(!compact);
    if (compact) line->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
    line->setProperty("value",true);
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

void compareReplays(QWidget* parent,const QString& runs,const QString& current)
{
    auto* dialog=new QDialog(parent);
    dialog->setWindowTitle("回放策略对比");
    dialog->setObjectName("replayComparison");
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->resize(800,630);
    auto* layout=new QVBoxLayout(dialog);
    auto* selectors=add(layout,new QHBoxLayout);
    const auto picker=[&](const QString& title) {
        add(selectors,new QLabel(title));
        auto* box=add(selectors,new QComboBox,1);
        box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        box->setMinimumContentsLength(12);
        return box;
    };
    auto* left=picker("基线");
    auto* right=picker("对照");
    auto* browse=add(selectors,new QPushButton("添加结果…"));
    auto* note=paragraph(layout);
    note->setObjectName("comparisonNote");
    auto* grid=add(layout,table(dialog,{"指标","基线","对照"}),1);
    grid->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    const auto load=[left,right](const QString& dir) {
        const auto path=QDir(dir).absolutePath();
        const auto existing=right->findData(path);
        if (existing>=0) return existing;
        const auto result=object(readFile(fileIn(path,"result.json")));
        if (result["scenario"]!="replay" || result["status"]!="passed") return -1;
        for (auto* box:{left,right}) box->addItem(QDir(path).dirName(),path);
        return right->count()-1;
    };
    if (!current.isEmpty()) load(current);
    const QDir root(runs);
    for (const auto& name:root.entryList(QDir::Dirs|QDir::NoDotAndDotDot,QDir::Time))
        load(root.filePath(name));
    if (left->count()>1) left->setCurrentIndex(1);
    const auto update=[left,right,note,grid] {
        const auto result=[](QComboBox* box) {
            return box->currentIndex()<0 ? QJsonObject{} :
                object(readFile(fileIn(box->currentData().toString(),"result.json")));
        };
        const auto a=result(left), b=result(right);
        if (a["status"]!="passed" || b["status"]!="passed" || left->currentIndex()==right->currentIndex())
        {
            note->setText("请选择两份不同的已通过回放结果。可从其他运行目录添加 result.json。");
            grid->setRowCount(0);
            return;
        }
        const auto ca=a["config"].toObject(), cb=b["config"].toObject();
        bool comparable=a["published"]==b["published"];
        for (auto key:{"manifest","capture","calibration","start","duration","loops","repeat","speed",
                       "no_record","queue","qos","model","confidence","vision_threads"})
            comparable &= ca[key]==cb[key];
        for (auto* box:{left,right})
            comparable &= QFileInfo(fileIn(box->currentData().toString(),"control.log")).size()==0;
        note->setText(comparable ? "输入配置与帧数一致。耗时为毫秒，CPU 以单核为 100%，缺失项显示 —。"
                                 : "输入、运行条件或帧数不同，或有回放控制记录。仅供查看，不宜直接比较。");
        tint(note,comparable ? Palette::track : Palette::amber);
        Rows rows;
        const auto column=[](const QJsonObject& r) {
            const auto c=r["config"].toObject(), p=r["perception"].toObject(), usage=r["resources"].toObject();
            const auto planning=r["streams"].toObject()["planning/tracks"].toObject();
            const auto fmt=[](const QJsonValue& n,double scale=1.,int digits=0) {
                return n.isDouble() ? QString::number(n.toDouble()/scale,'f',digits) : QString("—");
            };
            const auto ms=[&](const QJsonValue& n) { return fmt(n,1e6,2); };
            const auto input=c["capture"].isString() ? c["capture"].toString() : c["manifest"].toString();
            const QFileInfo file(input);
            return QStringList{file.fileName()=="manifest.tsv" ? file.dir().dirName() : file.fileName(),
                c["sync"].toString("strict"),QString::number(c["batch"].toInt(1)),c["prefetch"].toString("off"),
                fmt(p["lidar_to_decision_samples"]),ms(p["lidar_to_decision_p50_ns"]),
                ms(p["lidar_to_decision_p95_ns"]),ms(p["lidar_to_decision_p99_ns"]),ms(planning["p95_ns"]),
                ms(r["read_p95_ns"].toObject()["lidar"]),ms(r["lidar_read_block_p95_ns"]),fmt(p["camera_frames"]),fmt(p["radar_frames"]),
                fmt(p["pose_frames"]),fmt(p["sync_deadline_frames"]),fmt(p["degraded_frames"]),
                fmt(usage["cpu_pct_p50"],1,1),fmt(usage["peak_sampled_pss_kib"],1024,1)};
        };
        const auto x=column(a), y=column(b);
        const QStringList labels{"输入","融合策略","每次取样上限","点云预读","规则输出帧数","端到端 P50","端到端 P95",
            "端到端 P99","融合 → 规则 P95","点云读取 P95","发布端读阻塞 P95","相机匹配帧","雷达匹配帧","位姿有效帧",
            "超时帧","降级标记帧","CPU 中位数 (%)","采样峰值 PSS (MiB)"};
        for (int i=0;i<labels.size();++i) rows.append({labels[i],x.value(i),y.value(i)});
        fill(grid,rows);
    };
    for (auto* box:{left,right}) QObject::connect(box,&QComboBox::currentIndexChanged,dialog,update);
    QObject::connect(browse,&QPushButton::clicked,dialog,[=] {
        const auto file=QFileDialog::getOpenFileName(dialog,"选择回放结果",runs,"回放结果 (result.json)");
        if (file.isEmpty()) return;
        const int index=load(QFileInfo(file).absolutePath());
        if (index<0) note->setText("该文件不是已通过的回放结果，请重新选择。");
        else right->setCurrentIndex(index);
    });
    update();
    dialog->show();
}

SubscriberPanel::SubscriberPanel(QWidget* parent) : QWidget(parent)
{
    auto* layout=new QVBoxLayout(this);
    layout->setContentsMargins(6,4,6,4);
    auto* heading=add(layout,new QHBoxLayout);
    clock_=add(heading,new QLabel("等待业务输出"),1);
    clock_->setObjectName("sceneStatus");
    timeline_=add(heading,new QLabel);
    tabs_=add(layout,new QTabWidget,1);
    tabs_->setObjectName("viewMode");
    auto* overview=tabPage(tabs_,"点云俯视");
    overview->setContentsMargins(6,5,6,4);
    auto* controls=add(overview,new QHBoxLayout);
    controls->setSpacing(4);
    scene_=new BevView;
    scene_->setObjectName("bevCanvas");
    large_=new QDialog(this);
    large_->setWindowTitle("点云俯视 · Esc 返回");
    auto* canvas=new QVBoxLayout(large_);
    canvas->setContentsMargins(6,6,6,6);
    auto* expandedBar=add(canvas,new QHBoxLayout);
    expandedBar->setSpacing(4);
    expanded_=add(canvas,new BevView,1);
    const QStringList names{"点云","聚类框","融合目标","速度矢量","雷达峰值","历史轨迹","相机 FOV"};
    const QColor dots[]{Palette::camera,Palette::cluster,Palette::ok,Palette::fused,
                        Palette::radar,Palette::track,Palette::camera};
    auto* settings=add(overview,new QHBoxLayout);
    const auto makeTools=[&](BevView* view,QHBoxLayout* bar,QHBoxLayout* options) {
        QList<QPushButton*> layers;
        for (int i=0;i<BevView::LayerCount;++i)
        {
            QPixmap dot(8,8);
            dot.fill(Qt::transparent);
            QPainter painter(&dot);
            painter.setRenderHint(QPainter::Antialiasing);
            painter.setPen(Qt::NoPen);
            painter.setBrush(dots[i]);
            painter.drawEllipse(1,1,6,6);
            painter.end();
            auto* toggle=add(bar,new QPushButton(names[i]));
            toggle->setProperty("layer",true);
            toggle->setCheckable(true);
            toggle->setChecked(i!=BevView::Clusters);
            toggle->setToolTip("显示或隐藏"+names[i]);
            toggle->setIconSize(dot.size());
            QIcon icon;
            icon.addPixmap(dot,QIcon::Normal,QIcon::On);
            dot.fill(Qt::transparent);
            icon.addPixmap(dot,QIcon::Normal,QIcon::Off);
            toggle->setIcon(icon);
            layers<<toggle;
            connect(toggle,&QPushButton::toggled,view,[view,i](bool on){ view->setLayer(BevView::Layer(i),on); });
        }
        auto* range=add(options,new QComboBox);
        range->setObjectName(view==scene_ ? "bevRange" : "expandedRange");
        for (int m:{30,60,100}) range->addItem(QString("%1 m").arg(m),m);
        range->setCurrentIndex(1);
        range->setToolTip("前向显示范围，放大范围不会增加传感器覆盖");
        auto* mode=add(options,new QComboBox);
        mode->addItems({"高度","反射强度"});
        auto* reset=add(options,new QPushButton("复位"));
        auto home=[range,view]{ view->resetView(range->currentData().toInt()); };
        connect(range,&QComboBox::currentIndexChanged,view,home);
        connect(mode,&QComboBox::currentIndexChanged,view,[view](int i){ view->setIntensity(i==1); });
        connect(reset,&QPushButton::clicked,view,home);
        struct Tools { QList<QPushButton*> layers; QComboBox *range,*mode; QPushButton* reset; };
        return Tools{layers,range,mode,reset};
    };
    const auto main=makeTools(scene_,controls,settings);
    const auto full=makeTools(expanded_,expandedBar,expandedBar);
    // Qt emits these signals only on a value change, so mirroring cannot recurse.
    const auto mirror=[](auto* a,auto* b,auto signal,auto setter) {
        connect(a,signal,b,setter);
        connect(b,signal,a,setter);
    };
    for (int i=0;i<BevView::LayerCount;++i)
        mirror(main.layers[i],full.layers[i],&QPushButton::toggled,&QPushButton::setChecked);
    mirror(main.range,full.range,&QComboBox::currentIndexChanged,&QComboBox::setCurrentIndex);
    mirror(main.mode,full.mode,&QComboBox::currentIndexChanged,&QComboBox::setCurrentIndex);
    connect(main.reset,&QPushButton::clicked,full.reset,&QPushButton::click);
    controls->addStretch();
    expandedBar->addStretch();
    auto* back=add(expandedBar,new QPushButton("返回   Esc"));
    connect(back,&QPushButton::clicked,large_,&QDialog::close);
    settings->addStretch();
    auto* focus=add(settings,new QPushButton("视觉优先"));
    focus->setCheckable(true);
    auto* expand=add(settings,new QPushButton("全屏 BEV"));
    expand->setObjectName("bevExpand");
    connect(expand,&QPushButton::clicked,this,[this] {
        expanded_->showFrame(latest_["streams"].toObject());
        large_->showFullScreen();
        large_->raise();
    });
    auto* split=add(overview,new QSplitter(Qt::Vertical),1);
    split->setChildrenCollapsible(false);
    split->setHandleWidth(6);
    split->addWidget(scene_);
    auto* detail=new QWidget;
    auto* bottom=new QHBoxLayout(detail);
    bottom->setContentsMargins(0,0,0,0);
    thumbnail_=add(bottom,new VisionView,3);
    auto* metrics=add(bottom,new QWidget,2);
    auto* metricsList=new QVBoxLayout(metrics);
    metricsList->setContentsMargins(0,0,0,0);
    metricsList->setSpacing(4);
    vision_=card(metricsList,"视觉",true);
    cloud_=card(metricsList,"点云",true);
    radar_=card(metricsList,"雷达",true);
    pose_=card(metricsList,"融合车速",true);
    pose_->setObjectName("alignedSpeed");
    decision_=card(metricsList,"模拟规则",true);
    split->addWidget(detail);
    split->setSizes({350,255});
    connect(focus,&QPushButton::toggled,this,[scene=scene_,metrics,focus](bool enabled) {
        scene->setHidden(enabled);
        metrics->setHidden(enabled);
        focus->setText(enabled ? "双视图" : "视觉优先");
    });
    legend_=paragraph(overview);
    legend_->setObjectName("bevLegend");
    legend_->setProperty("muted",true);
    timing_=paragraph(overview);
    timing_->setObjectName("bevTiming");
    auto* polar=tabPage(tabs_,"雷达回波");
    radarView_=add(polar,new BevView,1);
    radarStatus_=paragraph(polar);
    auto* list=tabPage(tabs_,"融合明细");
    targetStatus_=paragraph(list);
    targets_=table(this,{"ID","相机类别","前向 / 左向 (m)","纵向估速 (m/s)","回波强度","累计命中"});
    list->addWidget(targets_,1);
    auto* raw=tabPage(tabs_,"订阅快照");
    paragraph(raw,"scene 的业务结果，含采集时间戳。数组预览已截短，完整快照见 scene.json。");
    raw_=add(raw,new QPlainTextEdit,1);
    raw_->setReadOnly(true);
    connect(tabs_,&QTabWidget::currentChanged,this,[this] { render(); });
    display({});
}

quint64 SubscriberPanel::sourceTime(quint64 stamp) const
{
    // The publisher adds one period per replay loop. Previews use source timestamps.
    return period_ && stamp>=start_ ? start_+(stamp-start_)%period_ : stamp;
}

void SubscriberPanel::refresh(const QString& directory,bool active,quint64 start,quint64 period,bool defer)
{
    const bool waking=std::exchange(defer_,defer) && !defer;
    start_=start;
    period_=period;
    if (waking && current_==directory) render();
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
        stamp_.refresh(fileIn(directory,"scene.json"),[this](const QByteArray& data){ display(data); });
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
    if (large_->isVisible()) expanded_->showFrame(latest_["streams"].toObject());
    rendered_.fill(false);
    render();
}

void SubscriberPanel::render()
{
    const auto streams=latest_.value("streams").toObject();
    const auto cloud=streams["cloud"].toObject(),radar=streams["radar_summary"].toObject();
    const auto pose=streams["pose"].toObject(),decision=streams["decision"].toObject();
    const auto tracks=streams["tracks"].toObject(),vision=streams["vision"].toObject();
    const auto cameraTime=quint64(tracks["camera_us"].toInteger());
    const auto ref=utc(cloud);
    const bool same=ref && utc(tracks)==ref && cloud["seq"].isDouble() && cloud["seq"]==tracks["seq"];
    const bool aligned=same && tracks["pose_valid"].toBool();
    const auto before=quint64(tracks["pose_before_us"].toInteger());
    const auto after=quint64(tracks["pose_after_us"].toInteger());
    // Raw publisher preview needs an actual source sample, not the interpolation time.
    auto rawPose=utc(pose);
    if (aligned && before && before==after) rawPose=before;
    else if (aligned && before && before<=ref && ref<=after)
        rawPose=ref-before<=after-ref ? before : after;
    sourceStamps_={sourceTime(utc(vision)),sourceTime(ref),sourceTime(utc(radar)),sourceTime(rawPose)};

    const auto tab=tabs_->currentIndex();
    if (defer_ || tab<0 || rendered_[tab]) return;
    rendered_[tab]=true;
    const auto pid=latest_.value("observer_pid").toInteger();
    const auto count=std::count_if(streams.begin(),streams.end(),[](const QJsonValue& entry) {
        return entry.isObject() && !entry.toObject().isEmpty();
    });
    clock_->setText(!count ? "等待读取业务输出" :
        QString("scene%1   %2 / 6 路输出").arg(pid>0 ? " · PID "+QString::number(pid) : "").arg(count));
    if (tab==3)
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
    if (tab==1)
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
    if (tab==2)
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
    const auto age=[ref](quint64 t) {
        return t && ref ? QString::number((qint64(t)-qint64(ref))/1000.,'f',1)+" ms" : QString("—");
    };
    scene_->showFrame(streams);
    legend_->setText(cloud.isEmpty() ? "等待点云 · 可拖动中间分隔条调节画面" :
        cloud["point_format"]!="xyzi" ? "旧快照未保存实测点，请重新回放" :
        QString("蓝框 相机  ·  绿框 相机+雷达  ·  紫框 雷达  ·  灰框 聚类%1%2")
            .arg(scene_->radarAligned() ? "  ·  红点 强度峰" : "")
            .arg(scene_->hasFov() ? "" : "  ·  无视场数据"));
    QStringList syncState;
    const auto flags=same ? tracks["flags"].toInt() : 0;
    if (flags & drive::SYNC_DEADLINE) syncState<<"等待超时";
    if (flags & drive::SYNC_RADAR_REUSED) syncState<<"雷达复用";
    if (syncState.isEmpty() && (flags & drive::SYNC_DEGRADED)) syncState<<"降级";
    timing_->setText(QString("LiDAR #%1  ·  相机 %2  ·  雷达 %3  ·  位姿%4%5")
        .arg(displayValue(cloud,"seq"),same && cameraTime && cameraTime==utc(vision) ? age(cameraTime) : "未对齐",
             scene_->radarAligned() ? age(utc(radar)) : "未叠加",
             aligned ? "有效" : "未对齐",
             syncState.isEmpty() ? QString{} : " · "+syncState.join(" · ")));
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
    const auto speed=[](const QJsonObject& sample) {
        return sample["speed"].isDouble() ? QString::number(sample["speed"].toDouble()*3.6,'f',1)+" km/h" : QString("—");
    };
    pose_->setText(aligned ? speed(tracks) : "—");
    const auto ego=tracks["ego"].toArray();
    QStringList details;
    if (aligned && ego.size()==3)
        details << QString("融合帧 #%1 · 航向 %2° · X %3 · Y %4 m").arg(displayValue(tracks,"seq"))
            .arg(ego[2].toDouble()*180/3.141592653589793,0,'f',1).arg(ego[0].toDouble(),0,'f',1).arg(ego[1].toDouble(),0,'f',1);
    details << QString("最新状态 %1 · 相对点云 %2 · 累计 %3 m")
        .arg(speed(pose),age(utc(pose)),displayValue(pose,"distance_m",1));
    details << QString("最新航向 %1° · X %2 · Y %3 m")
        .arg(pose["yaw"].isDouble() ? QString::number(pose["yaw"].toDouble()*180/3.141592653589793,'f',1) : "—")
        .arg(displayValue(pose,"x",1),displayValue(pose,"y",1));
    pose_->setToolTip(details.join('\n'));
    const auto code=decision["count"].toInt();
    const bool evaluated=same && ref==utc(decision) && decision["seq"]==tracks["seq"];
    decision_->setText(!evaluated ? "等待同帧" : !code ? "未评估" :
        code==2 ? QString("近距提示 #%1").arg(displayValue(decision,"track_id")) : "未触发");
    tint(decision_,evaluated && code==2 ? Palette::warning : Palette::text);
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
    tabs_=add(layout,new QTabWidget);
    tabs_->setObjectName("viewMode");
    auto* scroll=new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* summaryBody=new QWidget;
    scroll->setWidget(summaryBody);
    tabs_->addTab(scroll,"易读视图");
    auto* summary=new QVBoxLayout(summaryBody);
    summary->setContentsMargins(2,2,2,2);
    stamp_=paragraph(summary);
    stamp_->setProperty("muted",true);
    auto* tiles=add(summary,new QHBoxLayout);
    QStringList names,headers;
    QList<QPair<QString,QString>> files;
    if (page_==Page::Topology)
    {
        names={"已观察主题","发布端口","订阅端口"};
        headers={"主题","取样端","帧/s","载荷/s","累计帧"};
        files={{"RouDi 端口","ports.tsv"},{"订阅队列","queues.tsv"},{"服务发现","discovery.tsv"},
                {"RouDi 吞吐","throughput.tsv"},{"应用取样","@traces"}};
    }
    else if (page_==Page::Memory)
    {
        names={"内存池","多读者匹配","共享内存用量"};
        headers={"组","块大小","使用率","已用 / 总量","峰值","最低空闲"};
        files={{"池快照","pools.tsv"},{"池历史","pool-history.tsv"},{"共享内存映射","maps.tsv"},{"Chunk 事件","@traces"}};
    }
    else
    {
        names={"/dev/shm 使用量","可用系统内存","采集进程 / 线程"};
        headers={"进程","PID","状态","CPU %","线程","RSS","PSS"};
        files={{"进程采样","processes.tsv"},{"系统采样","system.tsv"},{"共享内存映射","maps.tsv"}};
    }
    for (int i=0;i<3;++i) summary_[i]=card(tiles,names[i]);
    message_=paragraph(summary);
    if (page_==Page::Topology)
    {
        route_=add(summary,new RouteView,3);
        detail_=paragraph(summary);
        detail_->setObjectName("routeDetails");
        detail_->setMinimumHeight(40);
        route_->selected=[this](QString key) {
            focus_=key;
            topology();
        };
    }
    if (page_==Page::Resources) trends_=add(summary,new Trends);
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
        details_=new QTabWidget;
        auto* sampleLayout=tabPage(details_,"同一 Chunk 的收发记录");
        auto* mappingLayout=tabPage(details_,"进程共享内存映射");
        auto* pages=add(sampleLayout,new QHBoxLayout);
        filter_=add(pages,new QComboBox);
        filter_->setObjectName("chunkFilter");
        filter_->addItem("全部主题", QString{});
        for (const auto kind : {drive::Kind::Lidar, drive::Kind::Camera, drive::Kind::Radar, drive::Kind::State,
                                drive::Kind::Vision, drive::Kind::Cloud, drive::Kind::RadarResult, drive::Kind::Pose,
                                drive::Kind::Tracks, drive::Kind::Decision, drive::Kind::Stress})
        {
            const auto stream = QString::fromLatin1(drive::name(kind));
            filter_->addItem(topicName(stream), stream);
        }
        recent_=add(pages,new QPushButton("收发时间线"));
        connect(recent_, &QPushButton::clicked, this, [this] { showChunk(0); });
        pages->addStretch();
        chunkPage_=add(pages,new QSpinBox);
        chunkPage_->setObjectName("chunkPage");
        chunkPage_->setPrefix("页 ");
        chunkPage_->setRange(1,1);
        detail_=paragraph(sampleLayout);
        connect(chunkPage_,&QSpinBox::valueChanged,this,[this]{ memory(); });
        secondary_=table(this,{"样本","段 / 偏移","取样进程","已释放"});
        secondary_->setObjectName("chunkTable");
        sampleLayout->addWidget(secondary_);
        connect(filter_, &QComboBox::currentIndexChanged, this, [this] {
            const QSignalBlocker block(chunkPage_);
            chunkPage_->setValue(1);
            memory();
        });
        connect(secondary_, &QTableWidget::cellActivated, this, [this](int row, int) { showChunk(row); });
        mappings_=add(mappingLayout,table(this,{"进程","PID","共享段文件","虚拟地址范围","映射长度"}));
        paragraph(mappingLayout,"同一共享段在各进程的虚拟地址可以不同。映射长度表示地址范围，占用内存请查看系统资源页的 PSS。");
        summary->addWidget(details_,2);
        connect(details_,&QTabWidget::currentChanged,this,[this]{ refresh(folder_,active_,true); });
    }

    raw_=new RawTelemetry(files,this);
    tabs_->addTab(raw_,"原始数据");
    connect(tabs_,&QTabWidget::currentChanged,this,[this] { refresh(folder_,active_,true); });
    refresh({},false,true);
}

void TelemetryPanel::refresh(const QString& folder,bool active,bool force)
{
    if (folder_!=folder)
    {
        focus_.clear();
        if (chunkPage_) { const QSignalBlocker block(chunkPage_); chunkPage_->setValue(1); }
    }
    force=force || folder_!=folder || active_!=active;
    folder_=folder;
    active_=active;
    if (tabs_->currentIndex()!=0) return raw_->refresh(folder,active);
    traces_.refresh(folder);
    bool dirty=force || revision_!=traces_.revision();
    revision_=traces_.revision();
    auto sample=[&](const QString& name,qint64 tail=0) {
        dirty|=stamps_[name].refresh(observed(folder,name,active),[&](const QByteArray& data){ tables_[name]=rows(data); },tail);
    };
    if (page_==Page::Topology)
    {
        sample("ports.tsv");
        sample("playback.tsv");
        paused_=active && tables_["playback.tsv"].value(0).value(3)=="1";
        dirty|=active && !paused_; // The live 1 s rate window expires even without new events.
    }
    else
    {
        sample("system.tsv");
        if (page_==Page::Memory) sample("pools.tsv");
        if (page_==Page::Resources || details_->currentIndex()==1) sample("processes.tsv");
        if (page_==Page::Resources) sample("resources.tsv",16384);
        else if (details_->currentIndex()==1) sample("maps.tsv");
    }
    dirty|=stamps_["result"].refresh(folder.isEmpty() ? QString{} : fileIn(folder,"result.json"),
                                     [this](const QByteArray& data){ result_=object(data); });
    if (!dirty) return;
    stamp_->setText(folder.isEmpty() ? "运行后查看实测数据" :
                    active ? "实时采样  ·  RouDi / Linux" : "运行记录  ·  运行期间保存的最后快照");
    if (page_==Page::Topology) topology();
    else if (page_==Page::Memory) memory();
    else resources();
}

void TelemetryPanel::topology()
{
    QMap<QString,Route> routes;
    int publishers=0,subscribers=0;
    for (const auto& line:tables_.value("ports.tsv"))
    {
        if (line.size()!=5 || (line[0]!="PUB" && line[0]!="SUB")) continue;
        auto& route=routes[line[4]];
        const auto node=appKey(line[2]);
        route.ports<<line[0]+" "+line[1]+"  "+line[2];
        if (line[0]=="PUB") { route.pubs<<node; route.publishers[node]=line[1]; ++publishers; }
        else { route.subs<<node; route.subscribers[node]=line[1]; ++subscribers; }
    }
    const auto& trace=traces_.events();
    quint64 last=0;
    for (const auto& e:trace)
        if (e.type=="publish") last=std::max(last,e.ns);
    const auto right=active_ && !paused_ ? drive::ns() : last;
    const auto left=right>1000000000ULL ? right-1000000000ULL : 0;
    for (const auto& e:trace)
    {
        auto route=routes.find(e.stream);
        if (route==routes.end() || e.ns<left || (active_ && !paused_ && e.ns>right)) continue;
        if (e.type=="take") route->observed.insert(e.node);
        if (e.type=="publish") { route->bytes+=e.bytes; ++route->packets; }
    }
    for (const auto& match:traces_.fanout())
    {
        auto route=routes.find(match.publish.stream);
        if (route==routes.end() || match.publish.ns<left || match.publish.crc.isEmpty()) continue;
        for (const auto& r:match.readers) route->matched.insert(r.take.node);
    }
    const auto totals=active_ ? QJsonObject{} : result_["published"].toObject();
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
        .arg(paused_ ? "暂停前 1 s" : active_ ? "最近 1 s" : "最后发布窗口 1 s"));
}

void TelemetryPanel::memory()
{
    Rows pools;
    QList<QPair<int,int>> ranges;
    auto samples=tables_.value("pools.tsv");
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

    int failures=0,recovered=0,waits=0;
    for (const auto& row : traces_.events())
    {
        waits += row.type=="loan_wait_ns";
        failures += row.type=="loan_failed";
        recovered += row.type=="recovered";
    }
    const auto& matches=traces_.fanout();
    if (details_->currentIndex()==0) showEvidence(matches);
    else showMappings();
    const auto& result=result_;
    summary_[1]->setText(result.contains("same_chunk_fanout_samples") ?
                         QString("%1 条 · 整次运行").arg(result["same_chunk_fanout_samples"].toInteger()) :
                         QString("%1 条 · 最近事件").arg(matches.size()));
    const auto system=tables_.value("system.tsv");
    QString usage="—";
    for (const auto& row : system)
        if (row.size()>1 && row[0]=="dev_shm_used_bytes")
            usage=byteSize(row[1].toDouble());
    summary_[2]->setText(usage);
    const auto loanFailures=result.contains("loan_failures") ? result["loan_failures"].toInt() : failures;
    const auto recovers=result.contains("pool_recoveries") ? result["pool_recoveries"].toInt() : recovered;
    const auto delayed=!result.isEmpty() && !result.contains("loan_waits") ? QString("—") :
        QString::number(result.contains("loan_waits") ? result["loan_waits"].toInt() : waits);
    message_->setText(QString("%1 · 等待 %2 · 失败 %3 · 恢复 %4 · 黄线为使用峰值")
                      .arg(result.isEmpty() ? "近期借块" : "运行借块").arg(delayed).arg(loanFailures).arg(recovers));
}

void TelemetryPanel::showEvidence(const QList<ChunkTrace>& matches)
{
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
}

void TelemetryPanel::showMappings()
{
    QHash<QString,QString> names;
    for (const auto& row : tables_.value("processes.tsv"))
        if (row.size()==7 && row[0]!="pid") names.insert(row[0],portName(row[1]));
    Rows mappings;
    for (const auto& row : tables_.value("maps.tsv"))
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
    for (int i=0; i<timeline.size(); ++i)
    {
        events->item(i,0)->setToolTip(QString::number(timeline[i].ns)+" ns");
        events->item(i,0)->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        events->item(i,1)->setForeground(timeline[i].event=="take" ? Palette::camera : Palette::track);
        if (timeline[i].event=="publish")
            for (int column=0; column<events->columnCount(); ++column)
                events->item(i,column)->setBackground(Palette::selection);
    }
    layout->addWidget(events, 1);
    auto* help=paragraph(layout,"时间来自各进程的单调时钟埋点。悬停首列可看原始纳秒值。"
                            "release 仅代表该进程交还引用，缺少记录也可能是日志窗口截断。");
    help->setProperty("muted", true);
    auto* close = new QDialogButtonBox(QDialogButtonBox::Close);
    close->button(QDialogButtonBox::Close)->setText("关闭");
    QObject::connect(close, &QDialogButtonBox::rejected, window, &QDialog::close);
    layout->addWidget(close);
}

void TelemetryPanel::resources()
{
    trends_->refresh(tables_.value("resources.tsv"),traces_.events());
    const auto usage=tables_.value("processes.tsv");
    QHash<QString,double> system;
    for (const auto& row : tables_.value("system.tsv"))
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
