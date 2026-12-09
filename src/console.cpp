#include "console_views.hpp"
#include "drive/scene.hpp"

#include <QAction>
#include <QApplication>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QImageReader>
#include <QJsonDocument>
#include <QListWidget>
#include <QMenu>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QTabWidget>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <QUuid>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <iterator>

namespace
{
using console::fileIn;
using console::object;
using console::readFile;
using Samples = std::array<std::vector<drive::Event>,4>;
using Frames = std::array<int,4>;
const QStringList STREAM_NAMES{"camera","lidar","radar","state"};
const Frames NO_FRAMES{-1,-1,-1,-1};
const char* const TRUCKSCENES = "data/truckscenes/manifest.tsv";

QString argument(const QString& key)
{
    const auto values = QCoreApplication::arguments();
    const auto index = values.indexOf(key);
    return index >= 0 ? values.value(index+1) : QString{};
}

QString statusLabel(const QString& status)
{
    if (status=="passed") return "运行完成";
    if (status=="degraded") return "运行结束 · 有缺帧或结果缺失";
    if (status=="stopped") return "已停止";
    if (status=="failed") return "运行失败 · 查看日志";
    if (status=="running") return "实验进行中";
    return status;
}

QPlainTextEdit* text(QVBoxLayout* layout, int stretch=1)
{
    auto* edit = new QPlainTextEdit;
    edit->setReadOnly(true);
    edit->setMaximumBlockCount(800);
    edit->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    layout->addWidget(edit,stretch);
    return edit;
}

QSpinBox* parameter(QFormLayout* form, const QString& title, int min, int max, int value)
{
    auto* field=new QSpinBox;
    field->setRange(min,max);
    field->setValue(value);
    form->addRow(title,field);
    return field;
}

void renderImage(QLabel* panel, const QImage& pixels)
{
    if (pixels.isNull())
    {
        panel->clear();
        panel->setText("等待数据");
        return;
    }
    panel->setPixmap(QPixmap::fromImage(pixels).scaled(panel->size(),Qt::KeepAspectRatio,Qt::SmoothTransformation));
}

QString logTail(const QString& file)
{
    QFile input(file);
    if (!input.open(QIODevice::ReadOnly)) return {};
    if (input.size()>80000)
    {
        input.seek(input.size()-80000);
        input.readLine();
    }
    auto output=QString::fromUtf8(input.readAll());
    static const QRegularExpression ansi("\\x1b\\[[0-9;]*m");
    return output.remove(ansi);
}

QString eventFile(const drive::Event& event) { return QFile::decodeName(event.path.c_str()); }

int publishedSequence(const QString& directory,const QString& kind)
{
    QFile file(fileIn(directory,"trace-pub-"+kind+".tsv"));
    if (!file.open(QIODevice::ReadOnly)) return 0;
    if (file.size()>32000)
    {
        file.seek(file.size()-32000);
        file.readLine();
    }
    const auto tail=file.readAll().split('\n');
    for (auto line=tail.crbegin();line!=tail.crend();++line)
    {
        const auto fields=line->split('\t');
        if (fields.size()>=6 && fields[0]=="publish_done") return fields[5].toInt();
    }
    return 0;
}

int closestSample(const std::vector<drive::Event>& events,uint64_t stamp)
{
    if (events.empty()) return -1;
    auto sample=std::lower_bound(events.begin(),events.end(),stamp,
        [](const auto& event,uint64_t time){return event.stamp<time;});
    if (sample==events.end() || (sample!=events.begin() && stamp-std::prev(sample)->stamp < sample->stamp-stamp))
        --sample;
    return int(sample-events.begin());
}

QImage lidarImage(const QByteArray& cloud,const QString& coordinateLabel)
{
    if (cloud.isEmpty()) return {};
    QImage image(614,436,QImage::Format_RGB32);
    image.fill(QColor("#102538"));
    QPainter p(&image);
    const auto point=[](float x,float y){return QPointF(307-5*y,338-5*x);};
    for (int x=-10;x<=60;x+=10)
    {
        p.setPen(QColor(x==0 ? "#56747f" : "#284854"));
        p.drawLine(point(x,28),point(x,-28));
        p.setPen(QColor("#b4c9d6"));
        p.drawText(point(x,-28)+QPointF(8,4),QString::number(x)+" m");
    }
    p.setPen(QPen(QColor("#56747f"),1,Qt::DashLine));
    p.drawLine(point(-10,0),point(60,0));
    const qsizetype step=6*sizeof(float);
    const auto stride=step*std::max<qsizetype>(1,cloud.size()/step/8500);
    QColor colors[]{"#4b869b","#74dfca","#f6ba78"};
    QPolygonF points[3];
    for (qsizetype offset=0;offset+step<=cloud.size();offset+=stride)
    {
        float xyz[3];
        std::memcpy(xyz,cloud.constData()+offset,sizeof(xyz));
        if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])
            && xyz[0]>=-10 && xyz[0]<=60 && std::abs(xyz[1])<=28)
            points[xyz[2]<-0.8f ? 0 : xyz[2]<1.0f ? 1 : 2].append(point(xyz[0],xyz[1]));
    }
    for (int i=0;i<3;++i)
    {
        p.setPen(QPen(colors[i],1.5));
        p.drawPoints(points[i]);
    }
    p.setPen(QPen(QColor("#ecf4f7"),2));
    p.drawEllipse(point(0,0),4,4);
    p.drawText(QPointF(18,32),coordinateLabel);
    return image;
}

QImage trajectoryImage(const QVector<drive::Vehicle>& poses,int index)
{
    if (poses.empty() || index<0 || index>=poses.size()) return {};
    QImage image(614,436,QImage::Format_RGB32);
    image.fill(QColor("#102538"));
    QPainter p(&image);
    p.setRenderHint(QPainter::Antialiasing);
    auto minX=poses.front().x, maxX=minX, minY=poses.front().y, maxY=minY;
    for (const auto& pose : poses)
    {
        minX=std::min(minX,pose.x); maxX=std::max(maxX,pose.x);
        minY=std::min(minY,pose.y); maxY=std::max(maxY,pose.y);
    }
    const double scale=std::min(510/std::max(maxX-minX,1.0),306/std::max(maxY-minY,1.0));
    const QPointF center(307,219);
    QPolygonF route;
    for (const auto& pose : poses)
        route.append(center+QPointF(pose.x-(maxX+minX)/2,(maxY+minY)/2-pose.y)*scale);

    for (int x=47;x<580;x+=39)
    {
        p.setPen(QColor("#213e51"));
        p.drawLine(x,63,x,377);
    }
    for (int y=65;y<379;y+=39) p.drawLine(48,y,574,y);
    p.setPen(QPen(QColor("#577384"),3));
    p.drawPolyline(route);
    p.setPen(QPen(QColor("#78ddc7"),3));
    p.drawPolyline(route.constData(),index+1);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#f5a978"));
    p.drawEllipse(route.at(index),5,5);
    p.setPen(QPen(QColor("#f5a978"),2.2));
    const auto& now=poses.at(index);
    p.drawLine(route.at(index),route.at(index)+QPointF(std::cos(now.yaw),-std::sin(now.yaw))*20);
    p.setPen(QColor("#cfe0e7"));
    p.drawText(QPointF(21,34),QString("北 ↑    %1 km/h   ·   航向 %2°").arg(now.speed*3.6,0,'f',1)
               .arg(now.yaw*180/3.141592653589793,0,'f',1));
    const double marker=scale*10;
    p.drawLine(QPointF(25,400),QPointF(25+marker,400));
    p.drawText(QPointF(25,419),"10 m");
    return image;
}

class Dashboard final : public QWidget
{
  public:
    Dashboard()
    {
        setWindowTitle("DriveIPC · 智能驾驶 IPC 工程控制台");
        resize(1320,820);
        root_=qEnvironmentVariable("DRIVE_ROOT",QStringLiteral(DRIVE_SOURCE_DIR));
        binary_=QCoreApplication::applicationDirPath();
        runs_=fileIn(root_,"runs");
        roudi_=qEnvironmentVariable("ROUDI",QStringLiteral(DRIVE_ROUDI));
        QDir().mkpath(runs_);
        auto* layout=new QVBoxLayout(this);
        layout->setContentsMargins(14,10,14,10);
        auto* heading=new QHBoxLayout;
        layout->addLayout(heading);
        auto* title=new QLabel("DriveIPC");
        title->setObjectName("title");
        heading->addWidget(title);
        heading->addWidget(new QLabel("智能驾驶 IPC 工作台"));
        heading->addStretch();
        status_=new QLabel("就绪");
        status_->setObjectName("status");
        heading->addWidget(status_);

        auto* toolbar=new QHBoxLayout;
        layout->addLayout(toolbar);
        auto* menu=new QMenu(this);
        presets_=object(readFile(fileIn(root_,"config/truckscenes.json")));
        for (const auto entry : presets_["scenes"].toArray())
        {
            const auto scene=entry.toObject();
            menu->addAction(scene["label"].toString(),this,[this,id=scene["id"].toString()] {
                const auto file=presetManifest(id);
                if (QFileInfo::exists(file)) selectDataset(file);
                else prepareDataset(id);
            });
        }
        if (QFileInfo::exists(fileIn(root_,TRUCKSCENES)))
            menu->addAction("城市转弯 · 首版摘录",this,[this] { selectDataset(fileIn(root_,TRUCKSCENES)); });
        menu->addAction("打开其他数据清单…",this,[this] {
            const auto file=QFileDialog::getOpenFileName(this,"打开数据清单",
                manifest_.isEmpty() ? fileIn(root_,"data") : QFileInfo(manifest_).dir().path(),"TSV (*.tsv)");
            if (!file.isEmpty()) selectDataset(file);
        });
        datasetButton_=new QToolButton(this);
        datasetButton_->setText("数据场景");
        datasetButton_->setMenu(menu);
        datasetButton_->setPopupMode(QToolButton::InstantPopup);
        toolbar->addWidget(datasetButton_);
        source_=new QLabel("请选择数据场景");
        source_->setProperty("muted",true);
        source_->setTextInteractionFlags(Qt::TextSelectableByMouse);
        toolbar->addWidget(source_,1);
        run_=button(toolbar,"运行场景",[this] { start("replay"); });
        run_->setObjectName("primary");
        stop_=button(toolbar,"停止",[this] { worker_.terminate(); });

        tabs_=new QTabWidget;
        layout->addWidget(tabs_,1);
        createPublisher();
        subscriber_=new console::SubscriberPanel;
        tabs_->addTab(subscriber_,"订阅端 · SR");
        createMonitoring();
        createExperiments();
        createHistory();

        setStyleSheet(R"qt(
            QWidget { background:#f2f6fa; color:#153047; }
            QLabel#title { font-size:26px; font-weight:bold; }
            QLabel#status { background:#deeef3; color:#126074; padding:5px 11px; border-radius:5px; }
            QLabel[muted="true"] { color:#4e6474; }
            QWidget[card="true"],QWidget[card="true"] QLabel { background:#fff; }
            QWidget[card="true"] { border-radius:5px; }
            QLabel[value="true"] { color:#16455b; font-size:14px; font-weight:bold; }
            QLabel[screen="true"] { background:#102538; color:#e7f4f7; }
            QPushButton,QToolButton { background:white; border:1px solid #bdceda; border-radius:5px; padding:6px 11px; }
            QPushButton:hover,QToolButton:hover { background:#dceef3; }
            QPushButton:disabled,QToolButton:disabled { background:#e8edf1; color:#687985; }
            QPushButton#primary:enabled { background:#126c81; border-color:#126c81; color:white; font-weight:bold; }
            QPushButton#primary:hover { background:#095a70; }
            QTabWidget::pane { border:1px solid #ccd9e3; }
            QTabBar::tab { background:#e5eef4; padding:7px 14px; margin-right:2px; }
            QTabBar::tab:selected { background:white; color:#12667b; border-bottom:2px solid #168098; }
            QPlainTextEdit,QTableWidget,QListWidget { background:white; alternate-background-color:#f4f8fb; border:1px solid #d6e2eb; }
            QHeaderView::section { background:#e3eef4; color:#173751; padding:6px; border:0; border-right:1px solid #cfdce5; }
            QProgressBar { background:#e5edf2; color:#173751; text-align:center; border:1px solid #ccdce5; border-radius:4px; }
            QProgressBar::chunk { background:#88cbd2; }
        )qt");

        worker_.setProcessChannelMode(QProcess::MergedChannels);
        connect(&worker_,&QProcess::readyReadStandardOutput,this,[this] { readOutput(); });
        connect(&worker_,&QProcess::errorOccurred,this,[this](QProcess::ProcessError error) {
            if (error==QProcess::FailedToStart) status_->setText(worker_.errorString());
            buttons();
        });
        connect(&worker_,qOverload<int,QProcess::ExitStatus>(&QProcess::finished),this,
                [this](int code,QProcess::ExitStatus) { workerFinished(code); });
        connect(&tick_,&QTimer::timeout,this,[this] { updateView(); });
        connect(tabs_,&QTabWidget::currentChanged,this,[this] { lastFrames_=NO_FRAMES; updateView(); });
        connect(monitorTabs_,&QTabWidget::currentChanged,this,[this] { updateView(); });
        tick_.start(550);

        auto initial=argument("--manifest");
        if (initial.isEmpty())
            {
            initial=presetManifest(presets_["default"].toString());
            if (!QFileInfo::exists(initial)) initial=fileIn(root_,TRUCKSCENES);
        }
        if (QFileInfo::exists(initial)) selectDataset(initial);
        else status_->setText("请从数据场景菜单准备数据");
        const auto archived=argument("--open-run");
        if (!archived.isEmpty()) openRun(archived);
        const auto tab=argument("--tab");
        if (!tab.isEmpty()) tabs_->setCurrentIndex(tab.toInt());
        const auto monitor=argument("--monitor-tab");
        if (!monitor.isEmpty()) monitorTabs_->setCurrentIndex(monitor.toInt());
        if (QCoreApplication::arguments().contains("--raw"))
        {
            if (tabs_->currentIndex()==1) subscriber_->showRaw();
            else if (tabs_->currentIndex()==2)
            {
                if (auto* raw=monitorTabs_->currentWidget()->findChild<QTabWidget*>("viewMode")) raw->setCurrentIndex(1);
            }
        }
        const auto srLayer=argument("--sr-layer");
        if (!srLayer.isEmpty()) subscriber_->selectLayer(srLayer);
        const auto srPosition=argument("--sr-position");
        if (!srPosition.isEmpty()) subscriber_->seekArchive(srPosition.toDouble());
        const auto logView=argument("--log-view");
        if (!logView.isEmpty()) historyTabs_->setCurrentIndex(logView.toInt());
        if (QCoreApplication::arguments().contains("--demo"))
            QTimer::singleShot(0,this,[this] { start("replay"); });
        const auto shot=argument("--screenshot");
        if (!shot.isEmpty())
            QTimer::singleShot(1300,this,[this,shot] { if (grab().save(shot)) close(); else QApplication::exit(1); });
        buttons();
    }

  protected:
    void closeEvent(QCloseEvent* event) override
    {
        if (worker_.state()==QProcess::NotRunning) QWidget::closeEvent(event);
        else
        {
            closing_=true;
            worker_.terminate();
            event->ignore();
        }
    }

    void resizeEvent(QResizeEvent* event) override
    {
        QWidget::resizeEvent(event);
        lastFrames_=NO_FRAMES;
    }

  private:
    QPushButton* button(QHBoxLayout* layout,const QString& title,std::function<void()> call)
    {
        auto* item=new QPushButton(title,this);
        connect(item,&QPushButton::clicked,this,std::move(call));
        layout->addWidget(item);
        return item;
    }

    QLabel* image(QGridLayout* layout,const QString& title,int row,int column)
    {
        auto* box=new QVBoxLayout;
        auto* heading=new QLabel(title);
        auto* data=new QLabel("等待数据");
        data->setAlignment(Qt::AlignCenter);
        data->setMinimumSize(210,126);
        data->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Ignored);
        data->setStyleSheet("background:#102538;color:#e7f4f7;border-radius:5px;");
        box->addWidget(heading);
        box->addWidget(data,1);
        layout->addLayout(box,row,column);
        return data;
    }

    void createPublisher()
    {
        auto* page=new QWidget;
        auto* view=new QVBoxLayout(page);
        auto* images=new QGridLayout;
        images->setRowStretch(0,1);
        images->setRowStretch(1,1);
        images->setColumnStretch(0,1);
        images->setColumnStretch(1,1);
        view->addLayout(images,1);
        camera_=image(images,"相机 · 传感器图像",0,0);
        lidar_=image(images,"激光雷达 · XYZ 俯视投影",0,1);
        radar_=image(images,"毫米波雷达 · 车体坐标俯视",1,0);
        pose_=image(images,"车辆状态 · 实车位置与航向",1,1);
        auto* timeline=new QHBoxLayout;
        view->addLayout(timeline);
        timeline->addWidget(new QLabel("场景时间"));
        frames_=new QSlider(Qt::Horizontal);
        frames_->setEnabled(false);
        timeline->addWidget(frames_,1);
        frameLabel_=new QLabel;
        timeline->addWidget(frameLabel_);
        sensorStatus_=new QLabel("选择场景查看原始数据");
        sensorStatus_->setProperty("muted",true);
        sensorStatus_->setWordWrap(true);
        view->addWidget(sensorStatus_);
        connect(frames_,&QSlider::valueChanged,this,[this] { visualize(); });
        tabs_->addTab(page,"发布端");
    }

    void createMonitoring()
    {
        monitorTabs_=new QTabWidget;
        using Page=console::TelemetryPanel::Page;
        const QStringList labels{"通信拓扑","共享内存与 Chunk","系统资源"};
        const Page pages[]{Page::Topology,Page::Memory,Page::Resources};
        for (int i=0;i<3;++i)
            monitorTabs_->addTab(new console::TelemetryPanel(pages[i]),labels[i]);
        tabs_->addTab(monitorTabs_,"IPC 监控");
    }

    void createExperiments()
    {
        auto* page=new QWidget;
        auto* layout=new QVBoxLayout(page);
        auto* actions=new QHBoxLayout;
        layout->addLayout(actions);
        stress_=button(actions,"队列压力",[this] { start("stress"); });
        pool_=button(actions,"内存池耗尽",[this] { start("pool"); });
        bench_=button(actions,"四种 IPC 对照",[this] { start("bench"); });
        continuous_=button(actions,"持续负载",[this] { start("continuous"); });
        faults_=new QToolButton;
        faults_->setText("动态订阅与异常测试");
        auto* commands=new QMenu(faults_);
        const std::array<std::pair<QString,QString>,4> choices{{
            {"动态订阅","join"},{"取消订阅","leave"},{"模拟异常退出","crash"},{"重启订阅端","restart"}}};
        for (const auto& choice : choices)
            commands->addAction(choice.first,this,[this,choice] { message(choice.second,choice.first); });
        faults_->setMenu(commands);
        faults_->setPopupMode(QToolButton::InstantPopup);
        actions->addWidget(faults_);
        actions->addStretch();
        auto* params=new QHBoxLayout;
        layout->addLayout(params);
        auto* input=new QFormLayout;
        auto* readers=new QFormLayout;
        auto* replay=new QFormLayout;
        params->addLayout(input,1);
        params->addLayout(readers,1);
        params->addLayout(replay,1);
        bytes_=parameter(input,"载荷（KiB）",1,14000,1024);
        hz_=parameter(input,"每个发布者（Hz）",1,2000,100);
        sampleCount_=parameter(input,"样本数",2,5000,100);
        benchInput_=new QComboBox;
        benchInput_->addItem("场景 LiDAR","lidar");
        benchInput_->addItem("场景相机","camera");
        benchInput_->addItem("场景毫米波","radar");
        benchInput_->addItem("场景底盘状态","state");
        benchInput_->addItem("合成载荷","synthetic");
        input->addRow("对照载荷",benchInput_);
        connect(benchInput_,&QComboBox::currentIndexChanged,this,[this] { buttons(); });
        peers_=parameter(readers,"对照消费者",1,8,2);
        producers_=parameter(readers,"压力发布者",1,4,1);
        delay_=parameter(readers,"消费者延迟（ms）",0,1000,0);
        continuousLag_=parameter(readers,"持续压测慢端（ms）",0,1000,45);
        loops_=parameter(replay,"回放轮数",1,12,1);
        fifo_=parameter(replay,"队列容量",1,64,8);
        qos_=new QComboBox;
        qos_->addItem("丢弃较旧数据","drop");
        qos_->addItem("等待消费者","block");
        replay->addRow("队列满时",qos_);
        cpuCores_=parameter(replay,"实验限用 CPU 核数",0,std::max(1,QThread::idealThreadCount()),0);
        cpuCores_->setSpecialValueText("系统默认");
        poolSlots_=parameter(replay,"持续负载 Chunk 数",2,128,24);
        auto* help=new QLabel("四种 IPC 逐帧对照同一序列。持续负载使用实录 LiDAR 比较共享内存和 iceoryx。");
        help->setWordWrap(true);
        layout->addWidget(help);
        chart_=new QLabel;
        chart_->setAlignment(Qt::AlignCenter);
        chart_->setMinimumHeight(200);
        layout->addWidget(chart_,1);
        report_=text(layout,2);
        tabs_->addTab(page,"性能实验");
    }

    void createHistory()
    {
        auto* page=new QWidget;
        auto* layout=new QVBoxLayout(page);
        auto* actions=new QHBoxLayout;
        layout->addLayout(actions);
        historyRefresh_=button(actions,"读取 Redis 历史",[this] { start("history"); });
        folder_=button(actions,"打开本次运行目录",[this] {
            QDesktopServices::openUrl(QUrl::fromLocalFile(current_));
        });
        actions->addStretch();
        auto* columns=new QHBoxLayout;
        layout->addLayout(columns,1);
        history_=new QListWidget;
        columns->addWidget(history_,1);
        connect(history_,&QListWidget::itemDoubleClicked,this,[this](QListWidgetItem* item) {
            if (worker_.state()==QProcess::NotRunning) openRun(item->data(Qt::UserRole).toString());
        });
        historyTabs_=new QTabWidget;
        columns->addWidget(historyTabs_,3);
        auto* supervisor=new QWidget;
        auto* supervisorLayout=new QVBoxLayout(supervisor);
        logs_=text(supervisorLayout);
        historyTabs_->addTab(supervisor,"监督器输出");
        auto* processes=new QWidget;
        auto* processLayout=new QVBoxLayout(processes);
        logFiles_=new QComboBox;
        processLayout->addWidget(logFiles_,0,Qt::AlignLeft);
        processLogs_=text(processLayout);
        historyTabs_->addTab(processes,"进程日志");
        auto* redisPage=new QWidget;
        auto* redisLayout=new QVBoxLayout(redisPage);
        auto* redisPath=new QLabel("Redis 服务输出 · runs/redis/redis.log");
        redisPath->setProperty("muted",true);
        redisLayout->addWidget(redisPath);
        redisLogs_=text(redisLayout);
        historyTabs_->addTab(redisPage,"Redis 服务日志");
        connect(historyTabs_,&QTabWidget::currentChanged,this,[this] { updateLogs(); });
        connect(logFiles_,&QComboBox::currentIndexChanged,this,[this] { updateLogs(); });
        tabs_->addTab(page,"历史与日志");
    }

    void updateLogs()
    {
        const auto show=[](QPlainTextEdit* editor,QString content,const QString& empty) {
            if (content.isEmpty()) content=empty;
            if (editor->toPlainText()==content) return;
            auto* bar=editor->verticalScrollBar();
            const auto position=bar->value();
            const auto follow=position>=bar->maximum()-1;
            editor->setPlainText(content);
            bar->setValue(follow ? bar->maximum() : position);
        };
        if (historyTabs_->currentIndex()==2)
        {
            show(redisLogs_,logTail(fileIn(runs_,"redis/redis.log")),"执行一次带 Redis 的实验或读取 Redis 历史后查看日志。");
        }
        else if (historyTabs_->currentIndex()==1)
        {
            const auto available=current_.isEmpty() ? QStringList{} : QDir(current_).entryList({"*.log"},QDir::Files,QDir::Name);
            if (logDirectory_!=current_ || available!=logNames_)
            {
                const auto previous=logDirectory_==current_ ? logFiles_->currentText() : QString("roudi.log");
                const QSignalBlocker blocker(logFiles_);
                logFiles_->clear();
                logFiles_->addItems(available);
                const auto index=logFiles_->findText(previous);
                if (index>=0) logFiles_->setCurrentIndex(index);
                logNames_=available;
                logDirectory_=current_;
            }
            const auto selected=logFiles_->currentText();
            show(processLogs_,selected.isEmpty() ? QString{} : logTail(fileIn(current_,selected)),"本次运行暂未采集此进程的日志。");
        }
    }

    void clearDataset()
    {
        dataset_.reset();
        samples_={};
        poses_.clear();
        source_->setText("未找到本次运行的数据清单");
        const QSignalBlocker block(frames_);
        frames_->setEnabled(false);
        frames_->setRange(0,0);
        for (auto* panel : {camera_,lidar_,radar_,pose_}) renderImage(panel,{});
        frameLabel_->clear();
        sensorStatus_->setText("选择数据场景查看发布端输入");
        subscriber_->loadDataset({},samples_[3]);
        manifest_.clear();
        lastFrames_=NO_FRAMES;
    }

    bool loadDataset(const QString& file)
    {
        try
        {
            auto data=drive::openManifest(QFile::encodeName(file).toStdString());
            Samples samples;
            for (const auto& event : data->events())
            {
                const auto stream=static_cast<unsigned>(event.stream);
                if (stream<samples.size()) samples[stream].push_back(event);
            }
            const auto meta=object(readFile(fileIn(QFileInfo(file).absolutePath(),"source.json")));
            const auto radarSource=meta["radar_channels"].toArray();
            radarLegend_="毫米波 · 青色相对接近，橙色相对远离，浅黄接近零相对径向速度";
            const auto rates=meta["rates_hz"].toObject();
            sceneRates_=rates.isEmpty() ? QString{} : QString("采集频率  相机 %1 · LiDAR %2 · 雷达 %3 · 状态 %4 Hz")
                .arg(rates["camera"].toDouble(),0,'f',1).arg(rates["lidar"].toDouble(),0,'f',1)
                .arg(rates["radar"].toDouble(),0,'f',1).arg(rates["state"].toDouble(),0,'f',1);
            lidarFrame_=radarSource.isEmpty() ? "X ↑   点云原坐标" : "车头 ↑   车体坐标";
            manifest_=QFileInfo(file).absoluteFilePath();
            const auto sequence=meta["sequence"].toString();
            const auto dataset=meta["dataset"].toString(QFileInfo(file).fileName());
            auto label=meta["label"].toString();
            if (label.isEmpty() && sequence=="scene-fb64d203d417452f830ca73efed80c41-11") label="城市转弯";
            if (label.isEmpty()) label=sequence;
            source_->setText(label.isEmpty() ? dataset :
                QString("%1  ·  %2  ·  %3 s").arg(dataset,label).arg(meta["duration_s"].toDouble(),0,'f',1));
            source_->setToolTip(sequence.isEmpty() ? manifest_ : sequence+'\n'+manifest_);
            dataset_=std::move(data);
            samples_=std::move(samples);
            poses_.clear();
            for (const auto& event : samples_[3])
            {
                drive::Vehicle pose{};
                const auto body=readFile(eventFile(event));
                if (body.size()==sizeof(pose)) std::memcpy(&pose,body.constData(),sizeof(pose));
                poses_.append(pose);
            }
            subscriber_->loadDataset(manifest_,samples_[3]);
            const QSignalBlocker block(frames_);
            const auto n=samples_[timelineStream()].size();
            frames_->setRange(0,n ? int(n-1) : 0);
            frames_->setValue(0);
            lastFrames_=NO_FRAMES;
            return true;
        }
        catch (const std::exception& error)
        {
            status_->setText(QString::fromUtf8(error.what()));
            return false;
        }
    }

    unsigned timelineStream() const
    {
        for (unsigned i=0;i<samples_.size();++i) if (!samples_[i].empty()) return i;
        return 0;
    }

    void selectDataset(const QString& file)
    {
        if (!loadDataset(file)) return;
        current_.clear();
        shownScenario_.clear();
        status_->setText("数据场景就绪");
        showPublisher();
        updateView();
    }

    QString presetManifest(const QString& id) const { return fileIn(root_,"data/truckscenes/"+id+"/manifest.tsv"); }

    void prepareDataset(const QString& id)
    {
        pendingManifest_=presetManifest(id);
        launch("prepare", {pathForTool("truckscenes"),QFileInfo(pendingManifest_).absolutePath(),"--preset",id});
    }

    QString pathForTool(const QString& name) const { return fileIn(root_,"tools/"+name+".py"); }

    void openRun(const QString& dir)
    {
        if (!QFileInfo(dir).isDir())
        {
            status_->setText("本地运行目录不可用");
            return;
        }
        current_=QFileInfo(dir).absoluteFilePath();
        const auto result=object(readFile(fileIn(current_,"result.json")));
        const auto config=result["config"].toObject();
        shownScenario_=result["scenario"].toString();
        const std::array<std::pair<QString,QSpinBox*>,7> fields{{
            {"loops",loops_},{"hz",hz_},{"samples",sampleCount_},{"consumers",peers_},
            {"producers",producers_},{"delay_ms",delay_},{"queue",fifo_}}};
        for (const auto& field : fields)
            if (config.contains(field.first)) field.second->setValue(config[field.first].toInt());
        if (config.contains("bytes")) bytes_->setValue(config["bytes"].toInt()/1024);
        if (config.contains("cpu_cores")) cpuCores_->setValue(config["cpu_cores"].toInt());
        if (config.contains("chunks")) poolSlots_->setValue(config["chunks"].toInt());
        if (config.contains("slow_ms")) continuousLag_->setValue(config["slow_ms"].toInt());
        if (shownScenario_=="bench")
        {
            const auto stream=benchInput_->findData(config["manifest"].isString() ? config["stream"].toString("lidar") : "synthetic");
            if (stream>=0) benchInput_->setCurrentIndex(stream);
        }
        const auto qos=qos_->findData(config["qos"].toString());
        if (qos>=0) qos_->setCurrentIndex(qos);
        if (shownScenario_=="replay" || shownScenario_=="continuous" ||
            (shownScenario_=="bench" && config["manifest"].isString()))
        {
            auto file=config["manifest"].toString();
            const auto marker=file.lastIndexOf("/data/truckscenes/");
            if (!QFileInfo::exists(file) && marker>=0) file=fileIn(root_,file.mid(marker+1));
            if (file.isEmpty() || !loadDataset(file)) clearDataset();
        }
        status_->setText(result.isEmpty() ? "已打开运行目录" : statusLabel(result["status"].toString()));
        const auto saved=logTail(fileIn(current_,"run.log"));
        logs_->setPlainText(saved.isEmpty() ? "归档运行的记录在进程日志中。" : saved);
        lastFrames_=NO_FRAMES;
        updateView();
    }

    void buttons()
    {
        const bool idle=worker_.state()==QProcess::NotRunning;
        datasetButton_->setEnabled(idle);
        run_->setEnabled(idle && bool(dataset_));
        stop_->setEnabled(!idle && mode_!="history");
        for (auto* item : {stress_,pool_,historyRefresh_}) item->setEnabled(idle);
        bench_->setEnabled(idle && (dataset_ || benchInput_->currentData().toString()=="synthetic"));
        continuous_->setEnabled(idle && bool(dataset_));
        faults_->setEnabled(!idle && (mode_=="stress" || mode_=="replay"));
        folder_->setEnabled(QFileInfo(current_).isDir());
        frames_->setEnabled(dataset_ && frames_->maximum()>0 && !activeReplay());
    }

    bool activeReplay() const { return worker_.state()!=QProcess::NotRunning && mode_=="replay"; }

    void start(const QString& scenario)
    {
        const auto recordedBench=scenario=="bench" && benchInput_->currentData().toString()!="synthetic";
        if (worker_.state()!=QProcess::NotRunning || ((scenario=="replay" || scenario=="continuous" || recordedBench) && !dataset_)) return;
        QStringList command{pathForTool(scenario=="bench" || scenario=="continuous" ? scenario : "run"),
                            "--bin",binary_,"--redis",fileIn(runs_,"redis")};
        if (scenario=="history")
        {
            command+="--history";
            launch(scenario,command);
            return;
        }
        const auto id=QUuid::createUuid().toString(QUuid::Id128).left(10);
        current_=fileIn(runs_,QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-")+id);
        control_=fileIn(runs_,id+".command");
        shownScenario_=scenario;
        lastFrames_=NO_FRAMES;
        if (scenario=="continuous")
        {
            command+=QStringList{"--roudi",roudi_,"--output",current_,"--manifest",manifest_,
                "--rates","native,"+QString::number(hz_->value()),"--queue",QString::number(fifo_->value()),
                "--slow-ms",QString::number(continuousLag_->value()),"--cpu-cores",QString::number(cpuCores_->value()),
                "--chunks",QString::number(poolSlots_->value())};
            launch(scenario,command);
            updateView();
            return;
        }
        command+=QStringList{"--roudi",roudi_,"--output",current_,"--bytes",QString::number(bytes_->value()*1024),
            "--hz",QString::number(hz_->value()),"--samples",QString::number(sampleCount_->value()),
            "--delay-ms",QString::number(delay_->value())};
        if (scenario=="bench")
        {
            command+=QStringList{"--consumers",QString::number(peers_->value()),"--cpu-cores",QString::number(cpuCores_->value())};
            if (recordedBench) command+=QStringList{"--manifest",manifest_,"--stream",benchInput_->currentData().toString()};
        }
        else command+=QStringList{"--manifest",manifest_.isEmpty() ? fileIn(root_,TRUCKSCENES) : manifest_,
            "--scenario",scenario,"--control",control_,"--loops",QString::number(loops_->value()),
            "--queue",QString::number(fifo_->value()),"--producers",QString::number(producers_->value()),
            "--qos",qos_->currentData().toString()};
        launch(scenario,command);
        if (scenario=="replay" && tabs_->currentIndex()>=2) tabs_->setCurrentIndex(0);
        if (scenario=="pool")
        {
            monitorTabs_->setCurrentIndex(1);
            tabs_->setCurrentIndex(2);
        }
        updateView();
    }

    void launch(const QString& mode,const QStringList& command)
    {
        if (worker_.state()!=QProcess::NotRunning) return;
        mode_=mode;
        processOutput_.clear();
        if (mode!="history") logs_->clear();
        status_->setText(mode=="prepare" ? "正在获取 TruckScenes 场景" : mode=="history" ? "正在读取 Redis" : "正在启动");
        worker_.setWorkingDirectory(root_);
        worker_.start("python3",command);
        buttons();
    }

    void readOutput()
    {
        const auto output=worker_.readAllStandardOutput();
        if (mode_=="history") processOutput_+=output;
        else
        {
            if (output.isEmpty()) return;
            logs_->appendPlainText(QString::fromUtf8(output).trimmed());
            if (mode_!="prepare" && QFileInfo(current_).isDir())
            {
                QFile runLog(fileIn(current_,"run.log"));
                if (runLog.open(QIODevice::Append)) runLog.write(output);
            }
            if (mode_=="prepare")
            {
                const auto line=QString::fromUtf8(output).trimmed().section('\n',-1);
                if (line.startsWith("Prepared source members"))
                    status_->setText("准备传感器文件  "+line.section(' ',-1));
            }
        }
    }

    void workerFinished(int code)
    {
        readOutput();
        if (mode_=="prepare")
        {
            if (code==0) selectDataset(pendingManifest_);
            else status_->setText("数据准备中止 · 查看日志");
        }
        else if (mode_=="history")
        {
            if (code==0)
            {
                history_->clear();
                for (const auto item : QJsonDocument::fromJson(processOutput_).array())
                {
                    const auto row=item.toObject();
                    auto* entry=new QListWidgetItem(row["id"].toString()+"    "+row["scenario"].toString()
                        +"    "+statusLabel(row["status"].toString()),history_);
                    entry->setData(Qt::UserRole,row["directory"].toString());
                }
                status_->setText(QString("Redis 历史 · %1 条").arg(history_->count()));
            }
            else
            {
                logs_->appendPlainText(QString::fromUtf8(processOutput_).trimmed());
                status_->setText("读取 Redis 失败 · 查看日志");
            }
        }
        else
        {
            const auto result=object(readFile(fileIn(current_,"result.json")));
            status_->setText(result.isEmpty() ? "运行结束 · 查看日志" : statusLabel(result["status"].toString()));
            if (mode_=="replay" && tabs_->currentIndex()==0)
            {
                const int sequence=publishedSequence(current_,STREAM_NAMES[timelineStream()]);
                if (sequence>0) frames_->setValue((sequence-1)%(frames_->maximum()+1));
            }
            QFile::remove(control_);
        }
        updateView();
        if (closing_) close();
    }

    void message(const QString& command,const QString& title)
    {
        if (control_.isEmpty()) return;
        QSaveFile file(control_);
        if (file.open(QIODevice::WriteOnly) && file.write(command.toUtf8())>0 && file.commit())
            status_->setText("已请求"+title);
    }

    void showPublisher()
    {
        const auto live=activeReplay();
        if (!dataset_) return;
        if (shownScenario_=="replay" && worker_.state()!=QProcess::NotRunning && mode_=="replay")
        {
            const int seq=publishedSequence(current_,STREAM_NAMES[timelineStream()]);
            if (seq>0)
            {
                const QSignalBlocker block(frames_);
                frames_->setValue((seq-1)%(frames_->maximum()+1));
            }
            status_->setText(seq>0 ? "正在发布真实传感器数据" : "等待 RouDi 和发布者就绪");
        }
        if (live && lastActiveReplay_!=live) lastFrames_=NO_FRAMES;
        lastActiveReplay_=live;
        visualize();
    }

    void visualize()
    {
        if (!dataset_) return;
        const unsigned reference=timelineStream();
        if (samples_[reference].empty()) return;
        Frames indices=NO_FRAMES;
        const bool live=activeReplay();
        const auto stamp=samples_[reference][size_t(frames_->value())].stamp;
        QStringList frameNames;
        for (unsigned i=0;i<samples_.size();++i)
        {
            if (samples_[i].empty()) continue;
            if (live)
            {
                const auto seq=publishedSequence(current_,STREAM_NAMES[i]);
                if (seq>0) indices[i]=int((seq-1)%samples_[i].size());
            }
            else indices[i]=closestSample(samples_[i],stamp);
            if (indices[i]>=0)
                frameNames<<QString("%1 %2/%3").arg(console::topicName(STREAM_NAMES[i]))
                    .arg(indices[i]+1).arg(samples_[i].size());
        }
        if (indices!=lastFrames_ || frameNames.empty())
        {
            const auto file=[&](unsigned i) {
                return indices[i]<0 ? QString{} : eventFile(samples_[i][size_t(indices[i])]);
            };
            if (indices[0]!=lastFrames_[0] || indices[0]<0)
            {
                QImageReader reader(file(0));
                const auto size=reader.size();
                if (size.isValid()) reader.setScaledSize(size.scaled(camera_->size()*2,Qt::KeepAspectRatio));
                renderImage(camera_,reader.read());
            }
            if (indices[1]!=lastFrames_[1] || indices[1]<0) renderImage(lidar_,lidarImage(readFile(file(1)),lidarFrame_));
            if (indices[2]!=lastFrames_[2] || indices[2]<0)
            {
                const auto body=readFile(file(2));
                if (drive::isRadarCloud(body.constData(),body.size()))
                    renderImage(radar_,console::radarImage(body));
                else
                {
                    const auto polar=QImage::fromData(body);
                    renderImage(radar_,polar.width()>11 ? polar.copy(11,0,polar.width()-11,polar.height()) : QImage{});
                }
            }
            if (indices[3]!=lastFrames_[3] || indices[3]<0) renderImage(pose_,trajectoryImage(poses_,indices[3]));
        }
        lastFrames_=indices;
        frameLabel_->setText(QString("%1 / %2 s").arg(double(stamp-samples_[reference].front().stamp)/1e6,0,'f',2)
                  .arg(double(samples_[reference].back().stamp-samples_[reference].front().stamp)/1e6,0,'f',2));
        sensorStatus_->setText((live ? "已发布帧  " : "数据集预览  ")+frameNames.join("   ·   ")
                               +"     |     "+radarLegend_+(sceneRates_.isEmpty() ? "" : '\n'+sceneRates_));
    }

    void updateView()
    {
        const int interval=activeReplay() && tabs_->currentIndex()==1 ? 120 : 550;
        if (tick_.interval()!=interval) tick_.setInterval(interval);
        if (activeReplay() && tabs_->currentIndex()!=0 && publishedSequence(current_,"camera")>0)
            status_->setText("正在发布真实传感器数据");
        const bool active=worker_.state()!=QProcess::NotRunning && mode_!="history" && mode_!="prepare";
        switch (tabs_->currentIndex())
        {
            case 0: showPublisher(); break;
            case 1: subscriber_->refresh(current_,active); break;
            case 2: static_cast<console::TelemetryPanel*>(monitorTabs_->currentWidget())->refresh(current_,active); break;
            case 3:
            {
                const auto report=readFile(fileIn(current_,"result.json"));
                if (report!=lastReport_)
                {
                    lastReport_=report;
                    const auto result=object(report);
                    if (result["scenario"].toString()=="continuous") showContinuous(result);
                    else if (result["scenario"].toString()=="bench") showBench(result);
                    else
                    {
                        report_->setPlainText(QString::fromUtf8(report));
                        drawBenchmark(result["runs"].toArray());
                    }
                }
                break;
            }
            case 4: updateLogs(); break;
        }
        buttons();
    }
    void showContinuous(const QJsonObject& result)
    {
        const auto cpus=result["cpu_affinity"].toArray();
        const auto affinity=cpus.isEmpty() ? QString{} : QString(" · %1 核").arg(cpus.size());
        chart_->setText("持续负载 · 丢弃较旧帧 · 实录 LiDAR"+affinity+"\n各订阅者的取样和掉帧来自实际帧序号");
        QStringList text{"机制     Hz      订阅者   慢端 ms     投递 MiB/s     最慢端 P99 (ms)    各端丢帧      峰值 Chunk"};
        for (const auto entry : result["runs"].toArray())
        {
            const auto row=entry.toObject();
            QStringList lost;
            auto readerP99=0.0;
            for (const auto reader : row["readers"].toArray())
            {
                const auto counts=reader.toObject();
                lost.append(QString::number(counts["subscriber_drops"].toInt()));
                readerP99=std::max(readerP99,counts["p99_ns"].toDouble());
            }
            text<<QString("%1 %2 %3 %4 %5 %6 %7 %8")
                .arg(row["method"].toString(),-8).arg(row["rate_label"].toString(),-8)
                .arg(row["consumers"].toInt(),-8).arg(row["delay_ms"].toInt(),-11)
                .arg(row["mib_s"].toDouble(),-14,'f',1).arg(readerP99/1e6,-19,'f',2)
                .arg(lost.join("/"),-13).arg(row["pool_peak"].isDouble() ? QString::number(row["pool_peak"].toInt()) : "—");
        }
        report_->setPlainText(text.join('\n'));
    }

    void showBench(const QJsonObject& result)
    {
        const auto rows=result["runs"].toArray();
        const auto config=result["config"].toObject();
        const auto first=rows.isEmpty() ? QJsonObject{} : rows[0].toObject();
        const auto sample=config["manifest"].isString() ? "场景 "+console::topicName(config["stream"].toString()) : QString("固定载荷");
        QStringList text{QString("%1 · %2 个录制样本 · %3 核 · 序列指纹 %4")
            .arg(sample).arg(first["recorded_frames"].toInt()).arg(result["cpu_affinity"].toArray().size())
            .arg(first["payload_signature"].toString("—")),
            "机制       轮次    交付数    P95 (ms)    P99 (ms)    交付 MiB/s    迟到时隙"};
        for (const auto item : rows)
        {
            const auto row=item.toObject();
            text<<QString("%1 %2 %3 %4 %5 %6 %7")
                .arg(row["method"].toString(),-10).arg(row["repeat"].toInt(),-7).arg(row["deliveries"].toInt(),-9)
                .arg(row["p95_ns"].toDouble()/1e6,-11,'f',3).arg(row["p99_ns"].toDouble()/1e6,-11,'f',3)
                .arg(row["mib_s"].toDouble(),-13,'f',2).arg(row["missed_schedule_slots"].toInt());
        }
        report_->setPlainText(text.join('\n'));
        drawBenchmark(rows);
    }

    void drawBenchmark(const QJsonArray& rows)
    {
        if (rows.isEmpty()) { chart_->clear(); return; }
        const auto names = QStringList{"pipe","uds","shm","iceoryx"};
        const QColor colors[] = {"#0c7291","#238357","#c17235","#39479c"};
        double limit = 0; int reps = 1;
        for (const auto row : rows)
        {
            const auto o=row.toObject();
            limit=std::max(limit,o["p95_ns"].toDouble());
            reps=std::max(reps,o["repeat"].toInt());
        }
        QImage bitmap(std::max(650,chart_->width()),215,QImage::Format_RGB32);
        bitmap.fill(Qt::white);
        QPainter painter(&bitmap);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(QColor("#1f3f53"));
        painter.drawText(25,22,"P95 · ms / 重复实验");
        painter.drawLine(95,174,bitmap.width()-25,174);
        for (qsizetype i=0;i<names.size();++i)
        {
            QPolygonF points;
            painter.setPen(QPen(colors[i],2));
            painter.drawText(10,66+i*24,names[i]);
            for (int rep=1;rep<=reps;++rep)
                for (const auto row : rows)
                {
                    const auto o=row.toObject();
                    if (o["method"].toString()!=names[i] || o["repeat"].toInt()!=rep) continue;
                    const auto x=110+(rep-1)*(bitmap.width()-150)/std::max(1,reps-1);
                    points<<QPointF(x,170-o["p95_ns"].toDouble()*135/std::max(1.0,limit));
                }
            painter.drawPolyline(points);
            for (const auto point : points) painter.drawEllipse(point,3,3);
        }
        painter.end();
        renderImage(chart_,bitmap);
    }

    QString root_,binary_,runs_,manifest_,roudi_,mode_,current_,control_,shownScenario_,radarLegend_,lidarFrame_;
    QJsonObject presets_;
    QString pendingManifest_,sceneRates_;
    QByteArray processOutput_,lastReport_;
    std::unique_ptr<drive::Dataset> dataset_;
    Samples samples_;
    QVector<drive::Vehicle> poses_;
    Frames lastFrames_=NO_FRAMES;
    QProcess worker_;
    QTimer tick_;
    bool closing_=false,lastActiveReplay_=false;
    QLabel *status_,*source_,*camera_,*lidar_,*radar_,*pose_,*frameLabel_,*sensorStatus_,*chart_;
    QPushButton *run_,*stop_,*stress_,*pool_,*bench_,*continuous_,*folder_,*historyRefresh_;
    QToolButton *datasetButton_,*faults_;
    QPlainTextEdit *report_,*logs_,*processLogs_,*redisLogs_;
    QListWidget* history_;
    QTabWidget *tabs_,*monitorTabs_,*historyTabs_;
    QSlider* frames_;
    console::SubscriberPanel* subscriber_;
    QSpinBox *loops_,*bytes_,*hz_,*sampleCount_,*peers_,*producers_,*delay_,*fifo_,*continuousLag_,*cpuCores_,*poolSlots_;
    QComboBox *qos_,*benchInput_,*logFiles_;
    QStringList logNames_;
    QString logDirectory_;
};
}

int main(int argc,char** argv)
{
    QApplication application(argc,argv);
    Dashboard workbench;
    workbench.show();
    return application.exec();
}
