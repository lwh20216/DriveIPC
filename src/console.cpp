#include "theme.hpp"
#include "console_views.hpp"
#include "run_storage.hpp"
#include <QMessageBox>
#include <QHeaderView>
#include <QTableWidget>
#include "drive/scene.hpp"

#include <QAction>
#include <QApplication>
#include <QBuffer>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDebug>
#include <QDir>
#include <QDockWidget>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QImageReader>
#include <QJsonDocument>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QScreen>
#include <QScrollBar>
#include <QSettings>
#include <QStandardPaths>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QTabWidget>
#include <QThread>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QUuid>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <iterator>
#include <optional>
#include <limits>

namespace
{
using console::fileIn;
using console::object;
using console::readFile;
using Samples = std::array<std::vector<drive::Event>,4>;
using Frames = std::array<int,4>;
const QStringList STREAM_NAMES{"camera","lidar","radar","state"};
const Frames NO_FRAMES{-1,-1,-1,-1};
const char* const ROUTE_B = "boreas-2025-02-22-11-24";
const char* const BOREAS = "boreas-2024-12-04-14-44";
constexpr int LAYOUT_VERSION=3;

QString elapsedLabel(uint64_t milliseconds)
{
    const auto seconds=milliseconds/1000;
    const auto minutes=seconds/60;
    return QString("%1:%2.%3").arg(minutes,2,10,QChar('0')).arg(seconds%60,2,10,QChar('0'))
                                 .arg(milliseconds/100%10);
}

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

int publishedFrame(const std::vector<drive::Event>& events,uint64_t seq)
{
    if (events.empty() || !seq) return -1;
    if (!events.back().sequence) return static_cast<int>((seq-1)%events.size());
    const auto index=(seq-1)%events.back().sequence+1;
    const auto it=std::lower_bound(events.begin(),events.end(),index,
        [](const drive::Event& event,uint64_t value) { return event.sequence<value; });
    return it!=events.end() && it->sequence==index ? static_cast<int>(it-events.begin()) : -1;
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

struct ReplayPosition
{
    uint64_t sourceFirst=0,start=0,end=0,period=0,cycles=0,media=0;
    bool paused=false;
    bool ready=false;
    uint64_t cycle() const { return period ? media/period : 0; }
    uint64_t playbackUtc() const { return start+std::min(end-start,period ? media%period : 0); }
    uint64_t positionMs() const { return (playbackUtc()-sourceFirst)/1000; }
};

ReplayPosition replayPosition(const QString& directory)
{
    const auto fields=readFile(fileIn(directory,"playback.tsv")).trimmed().split('\t');
    if (fields.size()!=9) return {};
    const auto now=drive::ns();
    const auto anchor=fields[0].toULongLong(), rate=fields[2].toULongLong();
    ReplayPosition out;
    out.media=fields[1].toULongLong();
    out.paused=fields[3]=="1";
    out.sourceFirst=fields[4].toULongLong();
    out.start=fields[5].toULongLong();
    out.end=fields[6].toULongLong();
    out.period=fields[7].toULongLong();
    out.cycles=fields[8].toULongLong();
    if (out.sourceFirst>out.start || out.start>out.end || !out.period || rate<100 || rate>4000) return {};
    out.ready=true;
    if (!out.paused && now>anchor) out.media+=(now-anchor)*rate/1000000;
    if (out.cycles) out.media=std::min(out.media,out.period*(out.cycles-1)+out.end-out.start);
    return out;
}

QImage lidarImage(const QByteArray& cloud,const QString& coordinateLabel)
{
    if (cloud.isEmpty()) return {};
    QImage image(614,436,QImage::Format_RGB32);
    image.fill(QColor("#09121e"));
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
    auto type=p.font(); type.setPixelSize(25); p.setFont(type);
    p.drawText(QPointF(18,32),coordinateLabel);
    return image;
}

QImage trajectoryImage(const QVector<drive::Vehicle>& poses,int index)
{
    if (poses.empty() || index<0 || index>=poses.size()) return {};
    QImage image(614,436,QImage::Format_RGB32);
    image.fill(QColor("#09121e"));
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
    const auto point=[&](const drive::Vehicle& pose) {
        return center+QPointF(pose.x-(maxX+minX)/2,(maxY+minY)/2-pose.y)*scale;
    };
    const auto stride=std::max<qsizetype>(1,poses.size()/1200);
    QPolygonF route, traversed;
    for (qsizetype i=0;i<poses.size();i+=stride)
    {
        route.append(point(poses[i]));
        if (i<index) traversed.append(route.back());
    }
    route.append(point(poses.back()));
    const auto current=point(poses[index]);
    traversed.append(current);

    for (int x=47;x<580;x+=39)
    {
        p.setPen(QColor("#213e51"));
        p.drawLine(x,63,x,377);
    }
    for (int y=65;y<379;y+=39) p.drawLine(48,y,574,y);
    p.setPen(QPen(QColor("#577384"),3));
    p.drawPolyline(route);
    p.setPen(QPen(QColor("#78ddc7"),3));
    p.drawPolyline(traversed);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#f5a978"));
    p.drawEllipse(current,5,5);
    p.setPen(QPen(QColor("#f5a978"),2.2));
    const auto& now=poses.at(index);
    p.drawLine(current,current+QPointF(std::cos(now.yaw),-std::sin(now.yaw))*20);
    auto type=p.font(); type.setPixelSize(26); p.setFont(type);
    p.setPen(QColor("#cfe0e7"));
    p.drawText(QPointF(21,34),QString("北 ↑    %1 km/h   ·   航向 %2°").arg(now.speed*3.6,0,'f',1)
               .arg(now.yaw*180/3.141592653589793,0,'f',1));
    const double marker=scale*10;
    p.drawLine(QPointF(25,400),QPointF(25+marker,400));
    p.drawText(QPointF(25,419),"10 m");
    return image;
}

class Dashboard final : public QMainWindow
{
  public:
    Dashboard()
    {
        setWindowTitle("DriveIPC · 多传感器 IPC 工作台");
        const auto available=QApplication::primaryScreen()->availableGeometry().size();
        resize(std::min(1920,available.width()),std::min(1080,available.height()));
        root_=qEnvironmentVariable("DRIVE_ROOT",QStringLiteral(DRIVE_SOURCE_DIR));
        binary_=QCoreApplication::applicationDirPath();
        runs_=fileIn(root_,"runs");
        roudi_=qEnvironmentVariable("ROUDI",QStringLiteral(DRIVE_ROUDI));
        QDir().mkpath(runs_);
        setDockOptions(AllowNestedDocks|AllowTabbedDocks|AnimatedDocks);
        setCorner(Qt::BottomLeftCorner,Qt::BottomDockWidgetArea);
        setCorner(Qt::BottomRightCorner,Qt::BottomDockWidgetArea);
        auto* controls=new QToolBar("回放控制",this);
        controls->setObjectName("playbackControls");
        controls->setMovable(false);
        addToolBar(controls);
        auto* bar=new QWidget(controls);
        bar->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Preferred);
        controls->addWidget(bar);
        auto* layout=new QVBoxLayout(bar);
        layout->setContentsMargins(9,4,9,5);
        status_=new QLabel("就绪");
        status_->setObjectName("status");
        viewMenu_=menuBar()->addMenu("视图");

        auto* toolbar=new QHBoxLayout;
        layout->addLayout(toolbar);
        auto* menu=new QMenu(this);
        for (const auto route : {BOREAS,ROUTE_B})
        {
            const auto id=QString::fromLatin1(route);
            auto* action=menu->addAction(QString(),this,[this,id] { chooseBoreas(id); });
            connect(menu,&QMenu::aboutToShow,this,[this,action,id] {
                const QString description=id==BOREAS ? "路线 A · 城市道路 · 169 s" : "路线 B · 雪地道路 · 368 s";
                const QString state=QFileInfo::exists(boreasManifest(id)) ? "本地" :
                    id==BOREAS ? "下载 12.9 GiB" : "下载 31.5 GiB";
                action->setText(description+"   ·   "+state);
                action->setToolTip(id);
            });
        }
        menu->addSeparator();
        menu->addAction("打开其他数据清单…",this,[this] {
            const auto file=QFileDialog::getOpenFileName(this,"打开数据清单",
                sourceFile_.isEmpty() ? fileIn(root_,"data") : QFileInfo(sourceFile_).dir().path(),"TSV (*.tsv)");
            if (!file.isEmpty()) selectDataset(file);
        });
        menu->addAction("打开录制文件…",this,[this] {
            const auto file=QFileDialog::getOpenFileName(this,"打开 DriveIPC 录制",runs_,"DriveIPC (*.drive)");
            if (!file.isEmpty()) selectDataset(file,true);
        });
        useRecording_=menu->addAction("使用本次运行的录制",this,[this] { selectDataset(fileIn(current_,"capture.drive"),true); });
        datasetButton_=new QToolButton(this);
        auto* brand=new QLabel("DriveIPC");
        brand->setObjectName("brand");
        toolbar->addWidget(brand);
        datasetButton_->setObjectName("scenePicker");
        datasetButton_->setText("数据场景");
        datasetButton_->setMenu(menu);
        datasetButton_->setPopupMode(QToolButton::InstantPopup);
        toolbar->addWidget(datasetButton_);
        source_=new QLabel("请选择数据场景");
        source_->setProperty("muted",true);
        source_->setTextInteractionFlags(Qt::TextSelectableByMouse);
        source_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        toolbar->addWidget(source_,1);
        run_=button(toolbar,"运行场景",[this] { start("replay"); });
        run_->setObjectName("primary");
        pause_=button(toolbar,"暂停",[this] {
            const auto position=replayPosition(current_);
            if (position.ready) message(position.paused ? "resume" : "pause",position.paused ? "继续" : "暂停");
        });
        pause_->setObjectName("pauseReplay");
        auto* pauseShortcut=new QShortcut(QKeySequence("Ctrl+Space"),this);
        pauseShortcut->setContext(Qt::ApplicationShortcut);
        connect(pauseShortcut,&QShortcut::activated,pause_,&QPushButton::click);
        stop_=button(toolbar,"停止",[this] { worker_.terminate(); });
        stop_->setObjectName("stop");
        storage_=button(toolbar,"清理缓存/录像",[this] { manageStorage(); });
        toolbar->addWidget(status_);
        auto* timeBar=new QHBoxLayout;
        layout->addLayout(timeBar);
        timeBar->addWidget(new QLabel("采集时间"));
        frames_=new QSlider(Qt::Horizontal);
        frames_->setObjectName("sharedTimeline");
        frames_->setRange(0,0);
        frames_->setSingleStep(1000);
        frames_->setPageStep(5000);
        frames_->setToolTip("拖动定位。正在运行时定位会从选中时刻重启回放链路。");
        timeBar->addWidget(frames_,1);
        frameLabel_=new QLabel("00:00.0 / 00:00.0");
        frameLabel_->setProperty("mono",true);
        timeBar->addWidget(frameLabel_);
        speed_=new QComboBox;
        speed_->setObjectName("replaySpeed");
        for (double speed:{0.25,0.5,0.75,1.0,1.5,2.0,3.0,4.0})
            speed_->addItem(QString::number(speed)+"×",speed);
        speed_->setCurrentIndex(3);
        timeBar->addWidget(speed_);
        repeating_=new QCheckBox("循环");
        record_=new QCheckBox("录制");
        record_->setChecked(true);
        timeBar->addWidget(repeating_);
        timeBar->addWidget(record_);
        connect(frames_,&QSlider::valueChanged,this,[this] {
            if (frames_->isSliderDown()) { updateTimeLabel(); return; }
            locate();
        });
        connect(frames_,&QSlider::sliderReleased,this,[this] { locate(); });
        for (const int direction:{-1,1})
        {
            auto* step=new QShortcut(QKeySequence(direction<0 ? "Ctrl+Left" : "Ctrl+Right"),this);
            step->setContext(Qt::ApplicationShortcut);
            connect(step,&QShortcut::activated,this,[this,direction] {
                if (frames_->isEnabled()) frames_->setValue(frames_->value()+direction*10000);
            });
        }
        connect(speed_,&QComboBox::currentIndexChanged,this,[this] {
            if (activeReplay()) message("speed "+speed_->currentData().toString(),"倍速切换");
        });
        createPublisher();
        subscriber_=new console::SubscriberPanel;
        dock(1,"03    订阅端   /   处理结果",subscriber_);
        createMonitoring();
        createExperiments();
        createHistory();
        auto* locations=viewMenu_->addMenu("浮动与停靠");
        int shortcut=0;
        for (auto* panel:docks_)
        {
            auto* action=locations->addAction(panel->windowTitle());
            action->setCheckable(true);
            action->setShortcut(QKeySequence(QString("Ctrl+Alt+%1").arg(++shortcut)));
            action->setShortcutContext(Qt::ApplicationShortcut);
            addAction(action);
            connect(action,&QAction::triggered,this,[panel](bool floating) {
                panel->show();
                panel->setFloating(floating);
                panel->raise();
            });
            connect(panel,&QDockWidget::topLevelChanged,action,&QAction::setChecked);
        }
        viewMenu_->addSeparator();
        viewMenu_->addAction("恢复默认布局",this,[this] { defaultLayout(); updateView(); });
        defaultLayout();
        saveLayout_=!QCoreApplication::arguments().contains("--fresh-layout") && argument("--screenshot").isEmpty();
        bool restored=false;
        if (saveLayout_)
        {
            QSettings settings("DriveIPC","Workbench");
            restoreGeometry(settings.value("geometry").toByteArray());
            if (settings.contains("panels")) restored=restoreState(settings.value("panels").toByteArray(),LAYOUT_VERSION);
        }
        if (!restored) QTimer::singleShot(60,this,[this] { balanceDocks(); });


        worker_.setProcessChannelMode(QProcess::MergedChannels);
        connect(&worker_,&QProcess::readyReadStandardOutput,this,[this] { readOutput(); });
        connect(&worker_,&QProcess::errorOccurred,this,[this](QProcess::ProcessError error) {
            if (error==QProcess::FailedToStart) status_->setText(worker_.errorString());
            buttons();
        });
        connect(&worker_,qOverload<int,QProcess::ExitStatus>(&QProcess::finished),this,
                [this](int code,QProcess::ExitStatus) { workerFinished(code); });
        connect(&tick_,&QTimer::timeout,this,[this] { updateView(); });
        connect(monitorTabs_,&QTabWidget::currentChanged,this,[this] { nextMonitor_=0; updateView(); });
        tick_.start(130);

        auto initial=argument("--manifest");
        const auto recording=argument("--capture");
        if (initial.isEmpty())
        {
            initial=boreasManifest(BOREAS);
            if (!QFileInfo::exists(initial)) initial=boreasManifest(ROUTE_B);
        }
        if (!recording.isEmpty()) selectDataset(recording,true);
        else if (QFileInfo::exists(initial)) selectDataset(initial);
        else status_->setText("请从数据场景菜单准备数据");
        const auto archived=argument("--open-run");
        if (!archived.isEmpty()) openRun(archived);
        const auto tab=argument("--tab");
        if (!tab.isEmpty()) focusDock(tab.toInt());
        const auto monitor=argument("--monitor-tab");
        if (!monitor.isEmpty()) monitorTabs_->setCurrentIndex(monitor.toInt());
        if (QCoreApplication::arguments().contains("--raw"))
        {
            if (tab.toInt()==1) subscriber_->showRaw();
            else if (tab.isEmpty() || tab.toInt()==2)
            {
                if (auto* raw=monitorTabs_->currentWidget()->findChild<QTabWidget*>("viewMode")) raw->setCurrentIndex(1);
            }
        }
        const auto rawSource=argument("--raw-source");
        if (!rawSource.isEmpty())
            if (auto* source=monitorTabs_->currentWidget()->findChild<QComboBox*>("rawSource"))
                source->setCurrentIndex(source->findData(rawSource));
        alignSource_->setChecked(!QCoreApplication::arguments().contains("--latest-input"));
        const auto position=argument("--position");
        if (!position.isEmpty())
        {
            if (dataset_) frames_->setValue(qRound(frames_->maximum()*std::clamp(position.toDouble(),0.0,1.0)));
            else subscriber_->seekArchive(position.toDouble());
        }
        const auto logView=argument("--log-view");
        if (!logView.isEmpty()) historyTabs_->setCurrentIndex(logView.toInt());
        if (const auto policy=qos_->findData(argument("--qos"));policy>=0) qos_->setCurrentIndex(policy);
        if (const auto rate=speed_->findData(argument("--speed").toDouble());rate>=0) speed_->setCurrentIndex(rate);
        if (!argument("--queue").isEmpty()) fifo_->setValue(argument("--queue").toInt());
        if (QCoreApplication::arguments().contains("--no-record")) record_->setChecked(false);
        if (QCoreApplication::arguments().contains("--demo"))
            QTimer::singleShot(0,this,[this] { start("replay"); });
        buttons();
    }

  protected:
    void closeEvent(QCloseEvent* event) override
    {
        if (worker_.state()==QProcess::NotRunning)
        {
            if (saveLayout_)
            {
                QSettings settings("DriveIPC","Workbench");
                settings.setValue("geometry",saveGeometry());
                settings.setValue("panels",saveState(LAYOUT_VERSION));
            }
            QMainWindow::closeEvent(event);
        }
        else
        {
            closing_=true;
            worker_.terminate();
            event->ignore();
        }
    }

    void resizeEvent(QResizeEvent* event) override
    {
        QMainWindow::resizeEvent(event);
        lastFrames_=NO_FRAMES;
    }

  private:
    void dock(unsigned index,const QString& title,QWidget* widget)
    {
        const QStringList ids{"publishers","subscribers","telemetry","experiments","history"};
        auto* panel=new QDockWidget(title,this);
        panel->setObjectName(ids.at(index));
        panel->setAllowedAreas(Qt::AllDockWidgetAreas);
        panel->setWidget(widget);
        docks_[index]=panel;
        addDockWidget(Qt::LeftDockWidgetArea,panel);
        viewMenu_->addAction(panel->toggleViewAction());
        connect(panel,&QDockWidget::topLevelChanged,this,[this] { lastFrames_=NO_FRAMES; });
    }

    void focusDock(int index)
    {
        if (index<0 || index>=int(docks_.size())) return;
        docks_[index]->show();
        docks_[index]->raise();
    }

    void defaultLayout()
    {
        for (auto* panel:docks_)
        {
            if (panel->isFloating()) panel->setFloating(false);
            removeDockWidget(panel);
        }
        addDockWidget(Qt::LeftDockWidgetArea,docks_[0]);
        splitDockWidget(docks_[0],docks_[2],Qt::Horizontal);
        splitDockWidget(docks_[2],docks_[1],Qt::Horizontal);
        addDockWidget(Qt::RightDockWidgetArea,docks_[3]);
        tabifyDockWidget(docks_[3],docks_[4]);
        docks_[3]->hide();
        docks_[4]->hide();
        for (int i=0;i<3;++i) docks_[i]->show();
        if (isVisible()) balanceDocks();
    }

    void balanceDocks()
    {
        const int left=std::min(width()*23/100,height()*42/100);
        const int center=(width()-left)*47/100;
        resizeDocks({docks_[0],docks_[2],docks_[1]},{left,center,width()-left-center},Qt::Horizontal);
    }

    QPushButton* button(QHBoxLayout* layout,const QString& title,std::function<void()> call)
    {
        auto* item=new QPushButton(title,this);
        connect(item,&QPushButton::clicked,this,std::move(call));
        layout->addWidget(item);
        return item;
    }

    QLabel* image(QGridLayout* layout,const QString& title,int row,int column,QLabel** label=nullptr)
    {
        auto* box=new QVBoxLayout;
        auto* strip=new QHBoxLayout;
        auto* heading=new QLabel(title);
        if (label) *label=heading;
        auto* badge=new QLabel;
        badge->setProperty("badge",true);
        strip->addWidget(heading);
        strip->addStretch();
        strip->addWidget(badge);
        badges_[row==0 ? 0 : row==2 ? 2 : column ? 3 : 1]=badge;
        auto* data=new QLabel("等待数据");
        data->setAlignment(Qt::AlignCenter);
        data->setMinimumSize(88,48);
        data->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Ignored);
        data->setProperty("screen",true);
        box->addLayout(strip);
        box->addWidget(data,1);
        layout->addLayout(box,row,column,1,row==1 ? 1 : 2);
        return data;
    }

    void createPublisher()
    {
        auto* page=new QWidget;
        auto* view=new QVBoxLayout(page);
        auto* images=new QGridLayout;
        view->setContentsMargins(8,7,8,8);
        images->setRowStretch(0,45);
        images->setRowStretch(1,23);
        images->setRowStretch(2,17);
        images->setColumnStretch(0,1);
        images->setColumnStretch(1,1);
        view->addLayout(images,1);
        camera_=image(images,"CAM   /   相机原帧",0,0);
        lidar_=image(images,"LiDAR   /   俯视",1,0);
        pose_=image(images,"POSE   /   轨迹",1,1);
        radar_=image(images,"RADAR   /   雷达强度",2,0,&radarTitle_);
        alignSource_=new QCheckBox("按订阅快照对照输入");
        alignSource_->setToolTip("按每路业务结果的采集时间查找对应输入。未匹配的流使用普通预览，不改变发布进度。");
        view->addWidget(alignSource_);
        connect(alignSource_,&QCheckBox::toggled,this,[this] { nextPublisher_=0; });
        sensorStatus_=new QLabel("选择场景查看原始数据");
        sensorStatus_->setProperty("muted",true);
        sensorStatus_->setWordWrap(true);
        view->addWidget(sensorStatus_);
        dock(0,"01    发布端   /   原始输入",page);
    }

    void createMonitoring()
    {
        monitorTabs_=new QTabWidget;
        using Page=console::TelemetryPanel::Page;
        const QStringList labels{"通信拓扑","共享内存与 Chunk","系统资源"};
        const Page pages[]{Page::Topology,Page::Memory,Page::Resources};
        for (int i=0;i<3;++i)
            monitorTabs_->addTab(new console::TelemetryPanel(pages[i],traces_),labels[i]);
        dock(2,"02    IPC 监控   /   iceoryx Classic",monitorTabs_);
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
        recovery_=button(actions,"故障自检",[this] { start("recovery"); });
        regression_=button(actions,"录制回归",[this] { start("regression"); });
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
        qos_->setCurrentIndex(1);
        replay->addRow("队列满时",qos_);
        cpuCores_=parameter(replay,"实验限用 CPU 核数",0,std::max(1,QThread::idealThreadCount()),0);
        cpuCores_->setSpecialValueText("系统默认");
        poolSlots_=parameter(replay,"持续负载 Chunk 数",2,128,24);
        auto* help=new QLabel("对照与持续负载可读取数据清单或录制文件。录制回归复跑两轮，比较传感器与算法结果。");
        help->setWordWrap(true);
        layout->addWidget(help);
        chart_=new QLabel;
        chart_->setAlignment(Qt::AlignCenter);
        chart_->setMinimumHeight(200);
        layout->addWidget(chart_,1);
        report_=text(layout,2);
        dock(3,"性能实验",page);
    }

    void manageStorage()
    {
        if (worker_.state()!=QProcess::NotRunning) return;
        const auto input=captureSource_ ? sourceFile_ : QString{};
        const auto entries=console::storedRuns(runs_,input);
        if (entries.empty())
        {
            QMessageBox::information(this,"缓存与录像","没有可清理的已结束运行。");
            return;
        }
        QDialog dialog(this);
        dialog.setWindowTitle("清理缓存与录像");
        dialog.resize(660,440);
        auto* layout=new QVBoxLayout(&dialog);
        auto* note=new QLabel("缓存包含 订阅快照与回看时间轴。全选会跳过正在使用的录像。\n仅删除勾选的文件，保留运行目录、日志、实验结果和原始数据集。");
        note->setWordWrap(true);
        layout->addWidget(note);
        auto* table=new QTableWidget(entries.size(),3);
        table->setHorizontalHeaderLabels({"运行目录","订阅缓存","录制文件"});
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->horizontalHeader()->setSectionResizeMode(0,QHeaderView::Stretch);
        table->horizontalHeader()->setSectionResizeMode(1,QHeaderView::ResizeToContents);
        table->horizontalHeader()->setSectionResizeMode(2,QHeaderView::ResizeToContents);
        layout->addWidget(table);
        for (int row=0;row<entries.size();++row)
        {
            const auto& entry=entries[row];
            table->setItem(row,0,new QTableWidgetItem(entry.name));
            for (int col:{1,2})
            {
                const auto size=col==1 ? entry.snapshots : entry.recording;
                const auto locked=col==2 && entry.inUse;
                auto* cell=new QTableWidgetItem(!size ? "—" : console::byteSize(size)+(locked ? "（使用中）" : ""));
                cell->setData(Qt::UserRole,size);
                if (size && !locked) cell->setCheckState(Qt::Unchecked);
                else cell->setFlags(Qt::NoItemFlags);
                table->setItem(row,col,cell);
            }
        }
        auto* actions=new QHBoxLayout;
        layout->addLayout(actions);
        auto* selectAll=new QCheckBox("全选");
        actions->addWidget(selectAll);
        auto* selected=new QLabel;
        actions->addWidget(selected,1);
        button(actions,"取消",[&dialog] { dialog.reject(); });
        auto* erase=button(actions,"删除所选",[&dialog] { dialog.accept(); });
        qint64 bytes=0;
        int captures=0;
        const auto update=[&] {
            bytes=0;
            captures=0;
            int available=0,checked=0;
            for (int row=0;row<table->rowCount();++row)
                for (int col:{1,2})
                {
                    const auto* cell=table->item(row,col);
                    if (!(cell->flags() & Qt::ItemIsEnabled)) continue;
                    ++available;
                    if (cell->checkState()==Qt::Checked)
                    {
                        ++checked;
                        bytes+=cell->data(Qt::UserRole).toLongLong();
                        if (col==2) ++captures;
                    }
                }
            selectAll->setEnabled(available>0);
            selectAll->setTristate(checked>0 && checked<available);
            selectAll->setCheckState(!checked ? Qt::Unchecked :
                                     checked==available ? Qt::Checked : Qt::PartiallyChecked);
            selected->setText(QString("已选 %1，含 %2 份录像").arg(console::byteSize(bytes)).arg(captures));
            erase->setEnabled(bytes>0);
        };
        connect(selectAll,&QCheckBox::clicked,&dialog,[&](bool all) {
            const QSignalBlocker block(table);
            for (int row=0;row<table->rowCount();++row)
                for (int col:{1,2})
                {
                    auto* cell=table->item(row,col);
                    if (cell->flags() & Qt::ItemIsEnabled) cell->setCheckState(all ? Qt::Checked : Qt::Unchecked);
                }
            update();
        });
        connect(table,&QTableWidget::itemChanged,&dialog,update);
        update();
        if (dialog.exec()!=QDialog::Accepted || !bytes) return;
        if (QMessageBox::warning(this,"永久删除所选文件",
            selected->text()+"。删除后无法恢复，依赖这些录像的历史运行将无法再次回放。确定删除？",
            QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel)!=QMessageBox::Yes) return;
        QStringList failed;
        for (int row=0;row<table->rowCount();++row)
        {
            const bool cache=table->item(row,1)->checkState()==Qt::Checked;
            const bool capture=table->item(row,2)->checkState()==Qt::Checked;
            if (!cache && !capture) continue;
            const auto& name=entries[row].name;
            failed.append(console::removeRunFiles(runs_,input,name,cache,capture));
            if (cache && QDir(current_)==QDir(fileIn(runs_,name))) subscriber_->refresh({},false);
        }
        if (!failed.empty()) QMessageBox::warning(this,"部分文件未能删除",failed.join('\n'));
        buttons();
        updateView();
    }

    void createHistory()
    {
        auto* page=new QWidget;
        auto* layout=new QVBoxLayout(page);
        auto* actions=new QHBoxLayout;
        layout->addLayout(actions);
        historyRefresh_=button(actions,redisAvailable_ ? "读取 Redis 历史" : "读取本地历史",[this] { start("history"); });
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
        historyTabs_->setTabVisible(2,redisAvailable_);
        connect(historyTabs_,&QTabWidget::currentChanged,this,[this] { updateLogs(); });
        connect(logFiles_,&QComboBox::currentIndexChanged,this,[this] { updateLogs(); });
        dock(4,"历史与日志",page);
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
        for (auto* badge:badges_) badge->clear();
        frameLabel_->clear();
        sensorStatus_->setText("选择数据场景查看发布端输入");
        sourceFile_.clear();
        captureSource_=false;
        firstUtc_=endUtc_=0;
        seekStartMs_=0;
        previewTime_.reset();
        lastFrames_=NO_FRAMES;
    }

    bool loadDataset(const QString& file,bool capture=false)
    {
        try
        {
            const auto path=QFile::encodeName(file).toStdString();
            auto data=capture ? drive::openCapture(path) : drive::openManifest(path);
            Samples samples;
            for (const auto& event : data->events())
            {
                const auto stream=static_cast<unsigned>(event.stream);
                if (stream<samples.size()) samples[stream].push_back(event);
            }
            const auto meta=capture ? QJsonObject{} : object(readFile(fileIn(QFileInfo(file).absolutePath(),"source.json")));
            radarLegend_="Navtech · 极坐标强度，无径向速度";
            const auto rates=meta["rates_hz"].toObject();
            sceneRates_=rates.isEmpty() ? QString{} : QString("Hz   CAM %1  ·  LiDAR %2  ·  雷达 %3  ·  状态 %4")
                .arg(rates["camera"].toDouble(),0,'f',1).arg(rates["lidar"].toDouble(),0,'f',1)
                .arg(rates["radar"].toDouble(),0,'f',1).arg(rates["state"].toDouble(),0,'f',1);
            lidarFrame_="车头 ↑   车体坐标";
            QVector<drive::Vehicle> poses;
            for (const auto& event : samples[3])
            {
                drive::Vehicle pose{};
                if (event.size==sizeof(pose)) data->read(event,&pose);
                poses.append(pose);
            }
            captureSource_=capture;
            sourceFile_=QFileInfo(file).absoluteFilePath();
            const auto sequence=meta["sequence"].toString();
            const auto dataset=meta["dataset"].toString(QFileInfo(file).fileName());
            auto label=meta["label"].toString();
            if (sequence==BOREAS) label="路线 A · 城市道路";
            if (sequence==ROUTE_B) label="路线 B · 雪地道路";
            if (label.isEmpty()) label=sequence;
            source_->setText(capture ? QString("IPC 录制 · %1 · %2 s%3").arg(QFileInfo(file).dir().dirName())
                                 .arg((data->events().back().stamp-data->events().front().stamp)/1e6,0,'f',1)
                                 .arg(data->calibration().empty() ? " · 无内嵌标定" : "") : label.isEmpty() ? dataset :
                                 QString("%1  ·  %2  ·  %3 s").arg(dataset,label).arg(meta["duration_s"].toDouble(),0,'f',1));
            source_->setToolTip(sequence.isEmpty() ? sourceFile_ : sequence+'\n'+sourceFile_);
            dataset_=std::move(data);
            samples_=std::move(samples);
            poses_=std::move(poses);
            const QSignalBlocker block(frames_);
            firstUtc_=dataset_->events().front().stamp;
            endUtc_=dataset_->events().back().stamp;
            frames_->setRange(0,int(std::min<uint64_t>((endUtc_-firstUtc_)/1000,86400000)));
            frames_->setValue(0);
            seekStartMs_=0;
            previewTime_.reset();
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

    void selectDataset(const QString& file,bool capture=false)
    {
        if (!loadDataset(file,capture)) return;
        current_.clear();
        shownScenario_.clear();
        status_->setText(capture ? "录制文件就绪" : "数据场景就绪");
        visualize();
        updateView();
    }

    QString boreasManifest(const QString& id) const { return fileIn(root_,"data/boreas/"+id+"/manifest.tsv"); }

    void chooseBoreas(const QString& id)
    {
        pendingManifest_=boreasManifest(id);
        if (QFileInfo::exists(pendingManifest_)) selectDataset(pendingManifest_);
        else launch("prepare",{pathForTool("boreas"),QFileInfo(pendingManifest_).absolutePath(),"--sequence",id});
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
        if (config.contains("speed"))
        {
            const auto index=speed_->findData(config["speed"].toDouble());
            if (index>=0) speed_->setCurrentIndex(index);
        }
        repeating_->setChecked(config["repeat"].toBool());
        record_->setChecked(!config["no_record"].toBool());
        if (shownScenario_=="bench")
        {
            const auto stream=benchInput_->findData(config["manifest"].isString() || config["capture"].isString()
                                                   ? config["stream"].toString("lidar") : "synthetic");
            if (stream>=0) benchInput_->setCurrentIndex(stream);
        }
        const auto qos=qos_->findData(config["qos"].toString());
        if (qos>=0) qos_->setCurrentIndex(qos);
        if (shownScenario_=="replay" || shownScenario_=="continuous" || shownScenario_=="regression" ||
            (shownScenario_=="bench" && (config["manifest"].isString() || config["capture"].isString())))
        {
            const bool recording=config["capture"].isString();
            auto file=config[recording ? "capture" : "manifest"].toString();
            const auto marker=file.lastIndexOf("/data/boreas/");
            if (!QFileInfo::exists(file) && marker>=0) file=fileIn(root_,file.mid(marker+1));
            if (file.isEmpty() || !loadDataset(file,recording)) clearDataset();
        }
        status_->setText(result.isEmpty() ? "已打开运行目录" : statusLabel(result["status"].toString()));
        if (shownScenario_=="replay") lastReplayPosition();
        const auto saved=logTail(fileIn(current_,"run.log"));
        logs_->setPlainText(saved.isEmpty() ? "归档运行的记录在进程日志中。" : saved);
        lastFrames_=NO_FRAMES;
        updateView();
    }

    void buttons()
    {
        const bool idle=worker_.state()==QProcess::NotRunning;
        const auto state=status_->text();
        const QString tone=state.contains("失败") || state.contains("错误") ? "color:#ffa0a1;background:#442337" :
            state.contains("暂停") || state.contains("缺帧") || state.contains("中止") ? "color:#ffcb83;background:#3e3223" : "";
        if (status_->styleSheet()!=tone) status_->setStyleSheet(tone);
        datasetButton_->setEnabled(idle);
        storage_->setEnabled(idle);
        useRecording_->setEnabled(idle && !current_.isEmpty() && QFileInfo::exists(fileIn(current_,"capture.drive")));
        run_->setEnabled(idle && bool(dataset_));
        run_->setText(captureSource_ ? "回放录制" : "运行场景");
        stop_->setEnabled(!idle && mode_!="history");
        pause_->setEnabled(activeReplay() && clockPosition_.ready && !pendingSeek_);
        pause_->setText(clockPosition_.paused ? "继续" : "暂停");
        speed_->setEnabled(idle || activeReplay());
        repeating_->setEnabled(idle);
        record_->setEnabled(idle);
        for (auto* item : {stress_,pool_,historyRefresh_,recovery_}) item->setEnabled(idle);
        regression_->setEnabled(idle && dataset_ && captureSource_);
        bench_->setEnabled(idle && (dataset_ || benchInput_->currentData().toString()=="synthetic"));
        continuous_->setEnabled(idle && bool(dataset_));
        faults_->setEnabled(!idle && (mode_=="stress" || mode_=="replay"));
        folder_->setEnabled(QFileInfo(current_).isDir());
        frames_->setEnabled(dataset_ && frames_->maximum()>0 && (idle || activeReplay()) && !pendingSeek_);
    }

    bool activeReplay() const { return worker_.state()!=QProcess::NotRunning && mode_=="replay"; }

    void start(const QString& scenario,bool paused=false)
    {
        const auto recordedBench=scenario=="bench" && benchInput_->currentData().toString()!="synthetic";
        if (worker_.state()!=QProcess::NotRunning || ((scenario=="replay" || scenario=="continuous" || recordedBench) && !dataset_)
            || (scenario=="regression" && !captureSource_)) return;
        const QStringList source{captureSource_ ? "--capture" : "--manifest",sourceFile_};
        QStringList command{pathForTool(scenario=="bench" || scenario=="continuous" || scenario=="regression" ? scenario : "run"),
                            "--bin",binary_};
        if (redisAvailable_) command+=QStringList{"--redis",fileIn(runs_,"redis")};
#ifndef DRIVE_VISION
        if (scenario=="replay" || scenario=="regression") command+=QStringList{"--model","off"};
#endif
        if (scenario=="history")
        {
            command+="--history";
            launch(scenario,command);
            return;
        }
        const auto id=QUuid::createUuid().toString(QUuid::Id128).left(10);
        current_=fileIn(runs_,QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-")+id);
        control_=fileIn(runs_,id+".command");
        commandId_=0;
        clockPosition_={};
        previewTime_.reset();
        shownScenario_=scenario;
        lastFrames_=NO_FRAMES;
        if (scenario=="regression")
        {
            command+=QStringList{"--roudi",roudi_,"--output",current_};
            command+=source;
            launch(scenario,command);
            updateView();
            return;
        }
        if (scenario=="continuous")
        {
            command+=source;
            command+=QStringList{"--roudi",roudi_,"--output",current_,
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
            if (recordedBench) command+=source+QStringList{"--stream",benchInput_->currentData().toString()};
        }
        else
        {
            if (scenario=="replay")
            {
                command+=source;
                command+=QStringList{"--start",QString::number(seekStartMs_/1000.0,'f',3),"--speed",speed_->currentData().toString()};
                if (paused) command+="--paused";
                if (repeating_->isChecked()) command+="--repeat";
                if (!record_->isChecked()) command+="--no-record";
                seekStartMs_=0;
            }
            command+=QStringList{"--scenario",scenario,"--control",control_,"--loops",QString::number(loops_->value()),
                "--queue",QString::number(fifo_->value()),"--producers",QString::number(producers_->value()),
                "--qos",qos_->currentData().toString()};
        }
        launch(scenario,command);
        if (scenario=="pool")
        {
            monitorTabs_->setCurrentIndex(1);
            focusDock(2);
        }
        updateView();
    }

    void launch(const QString& mode,const QStringList& command)
    {
        if (worker_.state()!=QProcess::NotRunning) return;
        mode_=mode;
        processOutput_.clear();
        if (mode!="history") logs_->clear();
        status_->setText(mode=="prepare" ? "正在准备真实传感器数据" : mode=="history" ? "正在读取历史" : "正在启动");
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
            else if (output.contains("Recovery:")) status_->setText("正在验证订阅者与资源恢复");
            else if (output.contains("Regression round")) status_->setText("正在比对两轮录制回放");
            else if (output.contains("Running ")) status_->setText("正在采集性能样本");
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
                status_->setText(QString("%1历史 · %2 条").arg(redisAvailable_ ? "Redis " : "本地").arg(history_->count()));
            }
            else
            {
                logs_->appendPlainText(QString::fromUtf8(processOutput_).trimmed());
                status_->setText("读取历史失败 · 查看日志");
            }
        }
        else
        {
            const auto result=object(readFile(fileIn(current_,"result.json")));
            status_->setText(result.isEmpty() ? "运行结束 · 查看日志" : statusLabel(result["status"].toString()));
            if (mode_=="replay" && !pendingSeek_) lastReplayPosition();
            if (!control_.isEmpty())
            {
                QFile::remove(control_);
                const QFileInfo path(control_);
                for (const auto& file:path.dir().entryList({path.fileName()+".[0-9]*"},QDir::Files))
                    QFile::remove(path.dir().filePath(file));
            }
            if (pendingSeek_ && !closing_)
            {
                const auto target=*pendingSeek_;
                pendingSeek_.reset();
                seekStartMs_=target.position;
                QTimer::singleShot(0,this,[this,target] { start("replay",target.paused); });
                return;
            }
        }
        updateView();
        if (closing_) close();
    }

    void message(const QString& command,const QString& title)
    {
        if (control_.isEmpty()) return;
        QSaveFile file(control_+"."+QString("%1").arg(++commandId_,8,10,QChar('0')));
        if (file.open(QIODevice::WriteOnly) && file.write(command.toUtf8())>0 && file.commit())
            status_->setText("已请求"+title);
    }

    void lastReplayPosition()
    {
        if (!dataset_ || current_.isEmpty()) return;
        uint64_t stamp=0;
        int index=-1;
        for (unsigned stream=0;stream<samples_.size();++stream)
        {
            const auto sample=traces_.publication(current_,STREAM_NAMES[stream]);
            if (sample.utc>stamp) stamp=sample.utc;
            if (stream==timelineStream()) index=publishedFrame(samples_[stream],sample.sequence);
        }
        if (!stamp && index>=0) stamp=samples_[timelineStream()][size_t(index)].stamp;
        if (stamp>=firstUtc_)
        {
            const QSignalBlocker block(frames_);
            frames_->setValue(int(std::min<uint64_t>((stamp-firstUtc_)/1000,frames_->maximum())));
        }
        updateTimeLabel();
    }

    void updateTimeLabel()
    {
        const auto loop=activeReplay() && clockPosition_.ready && (clockPosition_.cycles!=1)
            ? QString(" · 循环 %1").arg(clockPosition_.cycle()+1) : QString{};
        frameLabel_->setText(elapsedLabel(frames_->value())+" / "+elapsedLabel(frames_->maximum())+loop);
    }

    void locate()
    {
        if (!dataset_) return;
        updateTimeLabel();
        if (pendingSeek_) return;
        seekStartMs_=frames_->value();
        if (activeReplay())
        {
            pendingSeek_=Seek{seekStartMs_,clockPosition_.paused};
            status_->setText("正在定位 "+elapsedLabel(seekStartMs_));
            worker_.terminate();
            buttons();
            return;
        }
        previewTime_=firstUtc_+uint64_t(frames_->value())*1000;
        subscriber_->seekTime(*previewTime_);
        visualize();
    }

    QByteArray payload(unsigned stream,int index)
    {
        if (index<0) return {};
        const auto& event=samples_[stream][static_cast<size_t>(index)];
        QByteArray data(event.size,Qt::Uninitialized);
        try { dataset_->read(event,data.data()); }
        catch (const std::exception& error) { status_->setText(QString::fromUtf8(error.what())); return {}; }
        return data;
    }

    void visualize()
    {
        if (!dataset_) return;
        const unsigned reference=timelineStream();
        if (samples_[reference].empty()) return;
        const std::array<QSize,4> sizes{camera_->size(),lidar_->size(),radar_->size(),pose_->size()};
        if (sizes!=lastPanelSizes_)
        {
            lastPanelSizes_=sizes;
            lastFrames_=NO_FRAMES;
        }
        Frames indices=NO_FRAMES;
        const bool live=activeReplay();
        const auto stamp=firstUtc_+uint64_t(frames_->value())*1000;
        QStringList frameNames;
        const bool matching=alignSource_->isChecked() && !current_.isEmpty();
        int matched=0;
        for (unsigned i=0;i<samples_.size();++i)
        {
            if (samples_[i].empty()) continue;
            if (live)
            {
                const auto latest=traces_.publication(current_,STREAM_NAMES[i]);
                indices[i]=latest.utc ? closestSample(samples_[i],latest.utc) : publishedFrame(samples_[i],latest.sequence);
            }
            else indices[i]=closestSample(samples_[i],stamp);
            if (matching)
            {
                const auto requested=subscriber_->sourceStamp(i);
                const int index=closestSample(samples_[i],requested);
                if (requested && index>=0 && samples_[i][index].stamp==requested)
                {
                    indices[i]=index;
                    ++matched;
                }
            }
            if (indices[i]>=0)
                frameNames<<QString("%1 %2/%3").arg(console::topicName(STREAM_NAMES[i]))
                    .arg(indices[i]+1).arg(samples_[i].size());
        }
        if (indices!=lastFrames_ || frameNames.empty())
        {
            if (indices[0]!=lastFrames_[0] || indices[0]<0)
            {
                auto body=payload(0,indices[0]);
                QBuffer input(&body);
                input.open(QIODevice::ReadOnly);
                QImageReader reader(&input);
                const auto size=reader.size();
                if (size.isValid()) reader.setScaledSize(size.scaled(camera_->size()*2,Qt::KeepAspectRatio));
                renderImage(camera_,reader.read());
            }
            if (indices[1]!=lastFrames_[1] || indices[1]<0) renderImage(lidar_,lidarImage(payload(1,indices[1]),lidarFrame_));
            if (indices[2]!=lastFrames_[2] || indices[2]<0)
            {
                const auto body=payload(2,indices[2]);
                const auto polar=QImage::fromData(body);
                radarTitle_->setText("Navtech · 0–66 m 极坐标强度");
                if (polar.width()==6859 && polar.height()==400)
                {
                    const auto columns=int((66-drive::NAVTECH_OFFSET_M)/drive::NAVTECH_BIN_M);
                    renderImage(radar_,polar.copy(11,0,columns,polar.height()));
                }
                else renderImage(radar_,{});
            }
            if (indices[3]!=lastFrames_[3] || indices[3]<0) renderImage(pose_,trajectoryImage(poses_,indices[3]));
        }
        lastFrames_=indices;
        for (unsigned i=0;i<indices.size();++i)
            badges_[i]->setText(indices[i]<0 ? "—" : "#"+QString::number(indices[i]+1));
        const auto alignment=matching ? QString("快照匹配 %1 / 4 路 · ").arg(matched) : QString{};
        sensorStatus_->setText(alignment+(live ? "发布预览" : captureSource_ ? "录制预览" : "数据集预览")
                               +"\n"+radarLegend_+(sceneRates_.isEmpty() ? "" : '\n'+sceneRates_));
        sensorStatus_->setToolTip(frameNames.join('\n'));
    }

    void updateView()
    {
        if (!frames_) return;
        const auto now=drive::ns();
        const bool active=worker_.state()!=QProcess::NotRunning && mode_!="history" && mode_!="prepare";
        if (activeReplay() && !pendingSeek_)
        {
            clockPosition_=replayPosition(current_);
            if (clockPosition_.ready)
            {
                if (!frames_->isSliderDown())
                {
                    const QSignalBlocker block(frames_);
                    frames_->setValue(int(clockPosition_.positionMs()));
                }
                status_->setText(clockPosition_.paused ? "回放已暂停" : "正在发布真实传感器数据");
            }
        }
        updateTimeLabel();
        const bool align=alignSource_->isChecked() && docks_[0]->isVisible();
        if (docks_[1]->isVisible() || align)
        {
            if (!activeReplay() && archiveClockPath_!=current_)
            {
                archiveClockPath_=current_;
                archiveClock_=current_.isEmpty() ? ReplayPosition{} : replayPosition(current_);
            }
            const auto clock=activeReplay() ? clockPosition_ : archiveClock_;
            subscriber_->refresh(current_,active,clock.start,clock.period);
            if (!active && previewTime_) subscriber_->seekTime(*previewTime_);
        }
        if (docks_[0]->isVisible() && ((align && active) || now>=nextPublisher_))
        {
            visualize();
            nextPublisher_=now+240000000;
        }
        if (docks_[2]->isVisible() && (now>=nextMonitor_ || lastMonitor_!=current_ || liveMonitor_!=active))
        {
            static_cast<console::TelemetryPanel*>(monitorTabs_->currentWidget())->refresh(current_,active);
            lastMonitor_=current_;
            liveMonitor_=active;
            nextMonitor_=active ? now+400000000 : std::numeric_limits<uint64_t>::max();
        }
        if (docks_[3]->isVisible())
        {
            const auto report=current_.isEmpty() ? QByteArray{} : readFile(fileIn(current_,"result.json"));
            if (report!=lastReport_)
            {
                lastReport_=report;
                const auto result=object(report);
                if (result["scenario"].toString()=="continuous") showContinuous(result);
                else if (result["scenario"].toString()=="bench") showBench(result);
                else if (result["scenario"].toString()=="recovery") showRecovery(result);
                else if (result["scenario"].toString()=="regression") showRegression(result);
                else
                {
                    report_->setPlainText(QString::fromUtf8(report));
                    drawBenchmark(result["runs"].toArray());
                }
            }
        }
        if (docks_[4]->isVisible()) updateLogs();
        buttons();
    }

    void showRecovery(const QJsonObject& result)
    {
        chart_->clear();
        const auto recovery=result["recovery"].toObject();
        const auto streams=result["streams"].toObject();
        const auto fast=streams["fast/stress"].toObject();
        const auto slow=streams["slow/stress"].toObject();
        const auto held=recovery["crashed_while_holding"].toObject();
        report_->setPlainText(QString("故障自检 %1\n\n快速端 %2 / %3 帧 · 慢速端 %4 / %3 帧\n"
                                      "故障注入时持有 Chunk %5:%6 · ⟨序号 %7⟩\n"
                                      "进程 PID %8 → %9 · RouDi 清理 %10 · 新进程取样并释放 %11\n%12")
            .arg(statusLabel(result["status"].toString())).arg(fast["received"].toInt()).arg(fast["sent"].toInt())
            .arg(slow["received"].toInt()).arg(held["segment"].toInteger()).arg(held["offset"].toInteger())
            .arg(held["sequence"].toInteger()).arg(recovery["first_pid"].toInt()).arg(recovery["restarted_pid"].toInt())
            .arg(recovery["roudi_removed_runtime"].toBool() ? "已观测" : "—")
            .arg(recovery["restarted_subscriber_released"].toBool() ? "已观测" : "—").arg(result["detail"].toString()));
    }

    void showRegression(const QJsonObject& result)
    {
        chart_->clear();
        QStringList lines{"录制回归  "+statusLabel(result["status"].toString()),result["detail"].toString()};
        const auto topics=result["topics"].toObject();
        for (auto it=topics.begin();it!=topics.end();++it)
        {
            const auto metric=it.value().toObject();
            lines<<QString("%1  %2 帧  SHA-256 %3").arg(console::topicName(it.key()))
                .arg(metric["samples"].toInt()).arg(metric["sha256"].toString().left(16));
        }
        report_->setPlainText(lines.join('\n'));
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
        const auto sample=(config["manifest"].isString() || config["capture"].isString()) ? "场景 "+console::topicName(config["stream"].toString()) : QString("固定载荷");
        QStringList text{QString("%1 · %2 个录制样本 · %3 核 · 序列指纹 %4")
            .arg(sample).arg(first["recorded_frames"].toInt()).arg(result["cpu_affinity"].toArray().size())
            .arg(first["payload_signature"].toString("—")),
            "单向延迟 · CPU 按单核 100% 计 · PSS 为收发进程合计，RouDi 单列",
            "机制       轮次    交付数    P95 (ms)    P99 (ms)    交付 MiB/s    迟到    CPU %    PSS MiB    RouDi CPU % / MiB"};
        for (const auto item : rows)
        {
            const auto row=item.toObject();
            text<<QString("%1 %2 %3 %4 %5 %6 %7 %8 %9 %10")
                .arg(row["method"].toString(),-10).arg(row["repeat"].toInt(),-7).arg(row["deliveries"].toInt(),-9)
                .arg(row["p95_ns"].toDouble()/1e6,-11,'f',3).arg(row["p99_ns"].toDouble()/1e6,-11,'f',3)
                .arg(row["mib_s"].toDouble(),-13,'f',2).arg(row["missed_schedule_slots"].toInt(),-7)
                .arg(row.contains("cpu_pct") ? QString::number(row["cpu_pct"].toDouble(),'f',1) : "—",-8)
                .arg(row.contains("pss_kib") ? QString::number(row["pss_kib"].toDouble()/1024,'f',1) : "—",-10)
                .arg(row["roudi_pss_kib"].toInt()>0 ? QString("%1 / %2")
                     .arg(row["roudi_cpu_pct"].toDouble(),0,'f',1).arg(row["roudi_pss_kib"].toDouble()/1024,0,'f',1) : "—");
        }
        report_->setPlainText(text.join('\n'));
        drawBenchmark(rows);
    }

    void drawBenchmark(const QJsonArray& rows)
    {
        if (rows.isEmpty()) { chart_->clear(); return; }
        const auto names = QStringList{"pipe","uds","shm","iceoryx"};
        const QColor colors[] = {"#59d1ef","#69dfbb","#ffc37e","#a49bff"};
        double limit = 0; int reps = 1;
        for (const auto row : rows)
        {
            const auto o=row.toObject();
            limit=std::max(limit,o["p95_ns"].toDouble());
            reps=std::max(reps,o["repeat"].toInt());
        }
        QImage bitmap(std::max(650,chart_->width()),215,QImage::Format_RGB32);
        bitmap.fill(QColor("#09121e"));
        QPainter painter(&bitmap);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(QColor("#abcee6"));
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

    const bool redisAvailable_=!QStandardPaths::findExecutable("redis-server").isEmpty()
                            && !QStandardPaths::findExecutable("redis-cli").isEmpty();
    QString root_,binary_,runs_,sourceFile_,roudi_,mode_,current_,control_,shownScenario_,radarLegend_,lidarFrame_;
    QString pendingManifest_,sceneRates_;
    QByteArray processOutput_,lastReport_;
    std::unique_ptr<drive::Dataset> dataset_;
    Samples samples_;
    QVector<drive::Vehicle> poses_;
    Frames lastFrames_=NO_FRAMES;
    std::array<QSize,4> lastPanelSizes_{};
    std::array<QLabel*,4> badges_{};
    console::TraceIndex traces_;
    QProcess worker_;
    QTimer tick_;
    bool closing_=false,captureSource_=false,saveLayout_=true;
    struct Seek { int position; bool paused; };
    std::optional<Seek> pendingSeek_;
    std::optional<uint64_t> previewTime_;
    ReplayPosition clockPosition_,archiveClock_;
    QString archiveClockPath_;
    int seekStartMs_=0;
    uint64_t firstUtc_=0,endUtc_=0,nextPublisher_=0,nextMonitor_=0,commandId_=0;
    std::array<QDockWidget*,5> docks_{};
    QMenu* viewMenu_;
    QString lastMonitor_;
    bool liveMonitor_=false;
    QCheckBox *record_,*repeating_,*alignSource_;
    QComboBox* speed_;
    QLabel *status_,*source_,*camera_,*lidar_,*radar_,*radarTitle_,*pose_,*frameLabel_,*sensorStatus_,*chart_;
    QPushButton *storage_,*run_,*pause_,*stop_,*stress_,*pool_,*bench_,*continuous_,*recovery_,*regression_,*folder_,*historyRefresh_;
    QAction* useRecording_;
    QToolButton *datasetButton_,*faults_;
    QPlainTextEdit *report_,*logs_,*processLogs_,*redisLogs_;
    QListWidget* history_;
    QTabWidget *monitorTabs_,*historyTabs_;
    QSlider* frames_=nullptr;
    console::SubscriberPanel* subscriber_;
    QSpinBox *loops_,*bytes_,*hz_,*sampleCount_,*peers_,*producers_,*delay_,*fifo_,*continuousLag_,*cpuCores_,*poolSlots_;
    QComboBox *qos_,*benchInput_,*logFiles_;
    QStringList logNames_;
    QString logDirectory_;
};

int showWindow(QWidget& window)
{
    window.show();
    const auto shot = argument("--screenshot");
    if (!shot.isEmpty())
        QTimer::singleShot(QCoreApplication::arguments().contains("--demo") ? 6500 : 1300, &window, [&window, shot] {
            if (window.grab().save(shot)) window.close();
            else QApplication::exit(1);
        });
    return QApplication::exec();
}

// A trace export needs neither a dataset nor a running supervisor.
int openTrace()
{
    const auto path = argument("--trace");
    auto stream = argument("--stream");
    const auto seq = argument("--seq");
    bool valid = false;
    const auto number = seq.toULongLong(&valid);
    if (path.isEmpty() || (!seq.isEmpty() && !valid) || !QFileInfo::exists(path))
    {
        qWarning("Usage: drive-console --trace FILE_OR_RUN [--stream lidar] [--seq 196]");
        return 2;
    }
    console::TraceIndex index;
    index.refresh(path);
    // A single-frame export usually spans several derived topics. Start at its raw input.
    if (stream.isEmpty() && QFileInfo(path).isFile())
        for (const auto& entry:index.fanout())
            if (entry.publish.stream=="lidar" && (seq.isEmpty() || entry.publish.sequence==number))
                stream="lidar";
    for (const auto& sample : index.fanout())
    {
        if (!stream.isEmpty() && sample.publish.stream != stream) continue;
        if (!seq.isEmpty() && sample.publish.sequence != number) continue;
        QDialog window;
        console::setupChunkTimeline(&window, sample);
        return showWindow(window);
    }
    qWarning("No matching multi-reader sample in the recent events. Check stream, sequence and trace files.");
    return 1;
}
}

int main(int argc,char** argv)
{
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QApplication application(argc,argv);
    console::applyTheme(application);
    if (application.arguments().contains("--trace")) return openTrace();
    Dashboard workbench;
    return showWindow(workbench);
}
