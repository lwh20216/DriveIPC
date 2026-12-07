#include "drive/core.hpp"
#include <QApplication>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFontDatabase>
#include <QGridLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QListWidget>
#include <QMap>
#include <QPainter>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QSaveFile>
#include <QSpinBox>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>
#include <array>
#include <functional>
#include <QDesktopServices>
#include <cstring>
#include <cmath>

namespace
{
QByteArray read(const QString& file)
{
    QFile input(file);
    return input.open(QIODevice::ReadOnly) ? input.readAll() : QByteArray{};
}
QString path(const QString& prefix, const QString& file) { return QDir(prefix).filePath(file); }

class Dashboard final : public QWidget
{
  public:
    Dashboard()
    {
        setWindowTitle("DriveIPC · 智能驾驶 IPC 工程控制台");
        resize(1380, 850);
        root_ = qEnvironmentVariable("DRIVE_ROOT", QStringLiteral(DRIVE_SOURCE_DIR));
        binary_ = QCoreApplication::applicationDirPath();
        runs_ = path(root_, "runs");
        manifest_ = path(root_, "data/boreas/manifest.tsv");
        roudi_ = qEnvironmentVariable("ROUDI", QStringLiteral(DRIVE_ROUDI));
        QDir().mkpath(runs_);
        auto grid = new QVBoxLayout(this);
        auto* title = new QLabel("DriveIPC  /  域控制器进程通信", this);
        title->setObjectName("title");
        grid->addWidget(title);
        auto settings = new QHBoxLayout;
        grid->addLayout(settings);
        status_ = new QLabel("就绪", this);
        pick_ = button(settings, "选择数据清单", [this] {
            const auto file = QFileDialog::getOpenFileName(this, "选择 manifest.tsv", QFileInfo(manifest_).dir().path(), "TSV (*.tsv)");
            if (!file.isEmpty()) choose(file);
        });
        settings->addWidget(source_ = new QLabel(this), 1);
        settings->addWidget(status_);
        auto commands = new QHBoxLayout;
        grid->addLayout(commands);
        replay_ = button(commands, "真实数据运行", [this] { start("replay"); });
        stress_ = button(commands, "队列压力", [this] { start("stress"); });
        pool_ = button(commands, "内存池耗尽", [this] { start("pool"); });
        bench_ = button(commands, "对照实验", [this] { start("bench"); });
        stop_ = button(commands, "停止", [this] { worker_.terminate(); });
        auto join = button(commands, "动态订阅", [this] { message("join"); });
        auto leave = button(commands, "取消订阅", [this] { message("leave"); });
        auto crash = button(commands, "异常退出", [this] { message("crash"); });
        auto restart = button(commands, "重启订阅端", [this] { message("restart"); });
        controls_ = {join, leave, crash, restart};
        folder_ = button(commands, "打开实验目录", [this] {
            if (!current_.isEmpty()) QDesktopServices::openUrl(QUrl::fromLocalFile(current_));
        });
        commands->addStretch();

        tabs_ = new QTabWidget(this);
        grid->addWidget(tabs_, 1);
        auto scene = new QWidget(this);
        auto images = new QGridLayout(scene);
        camera_ = image(images, "5MP 相机 · 原始 PNG", 0, 0);
        lidar_ = image(images, "激光雷达 · XY 俯视采样", 0, 1);
        radar_ = image(images, "Navtech 雷达 · 原始强度（极坐标）", 2, 0);
        pose_ = image(images, "车辆轨迹 · Applanix ENU 后处理位姿", 2, 1);
        sensorStatus_ = new QLabel("从发布者日志定位当前数据帧", scene);
        images->addWidget(sensorStatus_,4,0,1,2);
        tabs_->addTab(scene, "真实传感器");

        auto topology = new QWidget(this);
        auto vertical = new QVBoxLayout(topology);
        vertical->addWidget(new QLabel("RouDi 动态发现与端口快照  /  匹配实例和主题；实际订阅状态见独立队列快照", topology));
        graph_ = new QLabel(topology);
        graph_->setAlignment(Qt::AlignCenter);
        graph_->setMinimumHeight(165);
        vertical->addWidget(graph_);
        topo_ = text(vertical);
        queue_ = text(vertical);
        flow_ = text(vertical);
        tabs_->addTab(topology, "通信拓扑");

        auto memory = new QWidget(this);
        auto memoryLayout = new QVBoxLayout(memory);
        memoryLayout->addWidget(new QLabel("RouDi MemoryPool 实测 · minFree 为历史最低空闲数", memory));
        pools_ = new QTableWidget(memory);
        pools_->setColumnCount(5);
        pools_->setHorizontalHeaderLabels({"池组", "Chunk 字节", "当前用量", "总数", "最少空闲"});
        pools_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        pools_->setEditTriggers(QAbstractItemView::NoEditTriggers);
        memoryLayout->addWidget(pools_, 1);
        memoryLayout->addWidget(new QLabel("应用埋点 · loan / publish / take / release · 共享段 ID + 相对偏移", memory));
        traces_ = text(memoryLayout);
        maps_ = text(memoryLayout);
        tabs_->addTab(memory, "共享内存与 Chunk");

        auto resources = new QWidget(this);
        auto resourcesLayout = new QVBoxLayout(resources);
        resourcesLayout->addWidget(new QLabel("Linux /proc · CPU 以单核为 100%，RSS 不跨进程相加，PSS 为分摊值，-1 表示不可用", resources));
        proc_ = text(resourcesLayout);
        system_ = text(resourcesLayout);
        tabs_->addTab(resources, "系统资源");

        auto tests = new QWidget(this);
        auto testsLayout = new QVBoxLayout(tests);
        auto parameters = new QHBoxLayout;
        testsLayout->addLayout(parameters);
        loops_ = param(parameters, "回放轮次", 1, 12, 1);
        bytes_ = param(parameters, "载荷 KiB", 1, 14000, 1024);
        hz_ = param(parameters, "每发布者 Hz", 1, 2000, 100);
        samples_ = param(parameters, "样本数", 2, 5000, 100);
        peers_ = param(parameters, "对照消费者", 1, 8, 2);
        producers_ = param(parameters, "压力发布者", 1, 4, 1);
        delay_ = param(parameters, "消费者延迟 ms", 0, 1000, 0);
        fifo_ = param(parameters, "FIFO", 1, 64, 8);
        qos_ = new QComboBox(tests);
        qos_->addItems({"drop","block"});
        parameters->addWidget(qos_);
        report_ = text(testsLayout);
        chart_ = new QLabel(tests);
        chart_->setAlignment(Qt::AlignCenter);
        chart_->setMinimumHeight(220);
        testsLayout->addWidget(chart_);
        tabs_->addTab(tests, "性能实验");

        auto history = new QWidget(this);
        auto historyLayout = new QVBoxLayout(history);
        auto historyActions = new QHBoxLayout;
        historyLayout->addLayout(historyActions);
        refresh_ = button(historyActions, "读取 Redis 历史", [this] { start("history"); });
        historyActions->addStretch();
        history_ = new QListWidget(history);
        historyLayout->addWidget(history_);
        connect(history_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* item) {
            if (worker_.state() != QProcess::NotRunning) return;
            const auto dir = item->data(Qt::UserRole).toString();
            if (QFileInfo::exists(dir))
            {
                current_ = dir;
                const auto config = QJsonDocument::fromJson(read(path(current_,"result.json"))).object()["config"].toObject();
                if (config.contains("loops")) loops_->setValue(config["loops"].toInt());
                if (config.contains("bytes")) bytes_->setValue(config["bytes"].toInt()/1024);
                if (config.contains("hz")) hz_->setValue(config["hz"].toInt());
                if (config.contains("samples")) samples_->setValue(config["samples"].toInt());
                if (config.contains("consumers")) peers_->setValue(config["consumers"].toInt());
                if (config.contains("producers")) producers_->setValue(config["producers"].toInt());
                if (config.contains("delay_ms")) delay_->setValue(config["delay_ms"].toInt());
                if (config.contains("queue")) fifo_->setValue(config["queue"].toInt());
                if (config.contains("qos")) qos_->setCurrentText(config["qos"].toString());
                updateView();
            }
            else status_->setText("本地实验目录不可用");
        });
        logs_ = text(historyLayout);
        tabs_->addTab(history, "Redis 历史与日志");

        setStyleSheet("QWidget { background:#f1f5f7; color:#153149; } QLabel#title {font-size:26px;font-weight:bold;} "
                      "QPushButton {background:white;border:1px solid #bdcbd6;border-radius:5px;padding:7px;} "
                      "QPushButton:hover {background:#dcecf4;} QPushButton:disabled {color:#7b8790;} "
                      "QPlainTextEdit,QTableWidget,QListWidget {background:white;border:1px solid #dbe4ea;} "
                      "QHeaderView::section {background:#e2edf1;padding:6px;}");
        worker_.setProcessChannelMode(QProcess::MergedChannels);
        connect(&worker_, &QProcess::readyReadStandardOutput, this, [this] {
            const auto value = worker_.readAllStandardOutput();
            processOutput_ += value;
            if (mode_ != "history") logs_->appendPlainText(QString::fromUtf8(value).trimmed());
        });
        connect(&worker_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
            status_->setText(worker_.errorString());
            buttons();
        });
        connect(&worker_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
                [this](int code, QProcess::ExitStatus) {
            processOutput_ += worker_.readAllStandardOutput();
            if (mode_ == "history")
            {
                const auto rows = QJsonDocument::fromJson(processOutput_).array();
                history_->clear();
                for (const auto& item : rows)
                {
                    auto row = item.toObject();
                    auto* entry = new QListWidgetItem(row["id"].toString() + "  " + row["scenario"].toString()
                                                       + "  " + row["status"].toString(), history_);
                    entry->setData(Qt::UserRole, row["directory"].toString());
                }
                status_->setText(code == 0 ? "已读取 Redis" : QString::fromUtf8(processOutput_).right(180));
            }
            else
            {
                updateView();
                const auto result = QJsonDocument::fromJson(read(path(current_,"result.json"))).object();
                status_->setText(result.isEmpty() ? "运行结束，请看日志" : result["status"].toString());
            }
            QFile::remove(control_);
            buttons();
            if (closing_) close();
        });
        connect(&tick_, &QTimer::timeout, this, [this] { updateView(); });
        tick_.start(600);
        choose(manifest_);
        buttons();
        const auto arguments = QCoreApplication::arguments();
        const auto open = arguments.indexOf("--open-run");
        if (open >= 0 && open + 1 < arguments.size())
            QTimer::singleShot(0, this, [this, arguments, open] { current_ = arguments[open+1]; updateView(); });
        const auto tab = arguments.indexOf("--tab");
        if (tab >= 0 && tab + 1 < arguments.size()) tabs_->setCurrentIndex(arguments[tab+1].toInt());
        if (arguments.contains("--demo")) QTimer::singleShot(0, this, [this] { start("replay"); });
        const auto shot = arguments.indexOf("--screenshot");
        if (shot >= 0 && shot + 1 < arguments.size())
            QTimer::singleShot(1300, this, [this, arguments, shot] { grab().save(arguments[shot+1]); close(); });
    }

  protected:
    void closeEvent(QCloseEvent* event) override
    {
        if (worker_.state() != QProcess::NotRunning)
        {
            closing_ = true;
            worker_.terminate();
            event->ignore();
        }
        else QWidget::closeEvent(event);
    }

  private:
    QPushButton* button(QHBoxLayout* layout, const QString& title, std::function<void()> call)
    {
        auto item = new QPushButton(title, this);
        connect(item, &QPushButton::clicked, this, std::move(call));
        layout->addWidget(item);
        return item;
    }
    static QPlainTextEdit* text(QVBoxLayout* layout)
    {
        auto edit = new QPlainTextEdit;
        edit->setReadOnly(true);
        edit->setMaximumBlockCount(800);
        edit->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        layout->addWidget(edit, 1);
        return edit;
    }
    static QSpinBox* param(QHBoxLayout* layout, const QString& title, int min, int max, int n)
    {
        layout->addWidget(new QLabel(title));
        auto value = new QSpinBox;
        value->setRange(min,max); value->setValue(n);
        layout->addWidget(value);
        return value;
    }
    static QLabel* image(QGridLayout* layout, const QString& title, int row, int column)
    {
        auto item = new QLabel("等待数据");
        item->setAlignment(Qt::AlignCenter);
        item->setMinimumSize(330,180);
        item->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Ignored);
        item->setStyleSheet("background:#102538; color:white; border-radius:5px");
        layout->addWidget(new QLabel(title),row,column);
        layout->addWidget(item,row+1,column);
        layout->setRowStretch(row+1,1);
        return item;
    }
    static void render(QLabel* panel, const QImage& pixels)
    {
        if (!pixels.isNull())
            panel->setPixmap(QPixmap::fromImage(pixels).scaled(panel->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }
    void choose(const QString& file)
    {
        for (auto& stream : samplesByType_) stream.clear();
        lastFrames_ = {-1,-1,-1,-1};
        try
        {
            dataset_ = drive::openManifest(QFile::encodeName(file).toStdString());
            manifest_ = file;
            for (const auto& entry : dataset_->events())
                samplesByType_[static_cast<unsigned>(entry.stream)].push_back(entry);
            auto meta = QJsonDocument::fromJson(read(path(QFileInfo(file).path(),"source.json"))).object();
            source_->setText(meta["sequence"].toString(QFileInfo(file).fileName()) + "  ·  "
                             + QString::number(dataset_->events().size()) + " 条");
            visualize();
        }
        catch (const std::exception& error) { dataset_.reset(); source_->setText(QString::fromUtf8(error.what())); }
        buttons();
    }
    void buttons()
    {
        const bool ready = worker_.state() == QProcess::NotRunning;
        for (auto button : {pick_, replay_, stress_, pool_, bench_, refresh_}) if (button) button->setEnabled(ready);
        if (replay_) replay_->setEnabled(ready && dataset_);
        if (stop_) stop_->setEnabled(!ready && mode_ != "history");
        for (auto button : controls_)
            button->setEnabled(!ready && (mode_ == "stress" || mode_ == "replay"));
        if (folder_) folder_->setEnabled(!current_.isEmpty());
    }
    void start(const QString& mode)
    {
        if (worker_.state() != QProcess::NotRunning) return;
        mode_ = mode;
        QStringList options{path(root_,mode == "bench" ? "tools/bench.py" : "tools/run.py"),
                            "--bin", binary_, "--redis", path(runs_,"redis")};
        if (mode == "history") options += "--history";
        else
        {
            const auto id = QUuid::createUuid().toString(QUuid::Id128).left(10);
            current_ = path(runs_, QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-") + id);
            control_ = path(runs_,id+".command");
            options += QStringList{"--roudi",roudi_,"--output",current_,"--bytes",QString::number(bytes_->value()*1024),
                "--hz",QString::number(hz_->value()),"--samples",QString::number(samples_->value()),
                "--delay-ms",QString::number(delay_->value())};
            if (mode == "bench") options += QStringList{"--consumers",QString::number(peers_->value())};
            else options += QStringList{"--manifest",manifest_,"--scenario",mode,"--control",control_,
                "--loops",QString::number(loops_->value()),"--queue",QString::number(fifo_->value()),"--producers",QString::number(producers_->value()),
                "--qos",qos_->currentText()};
            tabs_->setCurrentIndex(mode=="bench" ? 4 : mode=="pool" ? 2 : 0);
        }
        processOutput_.clear();
        logs_->clear();
        status_->setText("启动 " + mode);
        worker_.setWorkingDirectory(root_);
        worker_.start("python3", options);
        buttons();
    }
    void message(const QString& command)
    {
        if (control_.isEmpty()) return;
        QSaveFile file(control_);
        if (file.open(QIODevice::WriteOnly) && file.write(command.toUtf8()) > 0 && file.commit())
            status_->setText("已请求 " + command);
    }
    static int sequence(const QString& directory, const QString& kind)
    {
        const auto log = read(path(directory, "trace-pub-" + kind + ".tsv")).split('\n');
        for (auto i = log.crbegin(); i != log.crend(); ++i)
        {
            const auto line = i->split('\t');
            if (line.size() > 5 && line[0] == "publish") return line[5].toInt();
        }
        return 0;
    }
    QString sensorFile(unsigned index, int seq) const
    {
        const auto& entries = samplesByType_[index];
        if (entries.empty()) return {};
        return QFile::decodeName(entries[static_cast<size_t>(std::max(0,seq-1)) % entries.size()].path.c_str());
    }
    void visualize()
    {
        const int cam = sequence(current_,"camera"), lid = sequence(current_,"lidar"), radar = sequence(current_,"radar");
        const int motion = sequence(current_,"state");
        const std::array<int,4> frames{cam,lid,radar,motion};
        if (frames == lastFrames_) return;
        lastFrames_ = frames;
        render(camera_, QImage(sensorFile(0,cam)));
        auto polar = QImage(sensorFile(2,radar));
        if (!polar.isNull() && polar.width() > 11) render(radar_,polar.copy(11,0,polar.width()-11,polar.height()));
        const auto cloud = read(sensorFile(1,lid));
        if (!cloud.isEmpty())
        {
            QImage points(640,420,QImage::Format_RGB32);
            points.fill(QColor("#13293d"));
            QPainter pen(&points);
            pen.setPen(QPen(QColor("#527584"),1));
            pen.drawLine(320,12,320,408);
            pen.drawLine(12,210,628,210);
            pen.setPen(QPen(QColor("#62dfbc"),2));
            for (qsizetype i=0; i+24<=cloud.size(); i+=24*42)
            {
                float xy[2];
                std::memcpy(xy,cloud.constData()+i,sizeof(xy));
                if (std::isfinite(xy[0]) && std::isfinite(xy[1]) && std::abs(xy[0])<65 && std::abs(xy[1])<65)
                    pen.drawPoint(QPointF(320-5*xy[1],210-5*xy[0]));
            }
            pen.end();
            render(lidar_,points);
        }
        const auto& states = samplesByType_[3];
        QVector<QPointF> trajectory;
        for (const auto& entry : states)
        {
            const auto data = read(QFile::decodeName(entry.path.c_str()));
            if (data.size() != sizeof(drive::Vehicle)) continue;
            drive::Vehicle state{};
            std::memcpy(&state,data.constData(),sizeof(state));
            trajectory.append({state.x,state.y});
        }
        if (!trajectory.isEmpty())
        {
            QImage map(640,420,QImage::Format_RGB32);
            map.fill(QColor("#ecf4f6"));
            QPainter pen(&map);
            pen.setRenderHint(QPainter::Antialiasing);
            auto lo = trajectory.front(), hi = lo;
            for (const auto point : trajectory)
            {
                lo = {std::min(lo.x(),point.x()),std::min(lo.y(),point.y())};
                hi = {std::max(hi.x(),point.x()),std::max(hi.y(),point.y())};
            }
            const auto scale = std::min(560/std::max(hi.x()-lo.x(),1.0),350/std::max(hi.y()-lo.y(),1.0));
            QPolygonF line;
            for (const auto point : trajectory)
                line.append(QPointF(320,210)+QPointF(point.x()-(hi.x()+lo.x())/2,-point.y()+(hi.y()+lo.y())/2)*scale);
            pen.setPen(QPen(QColor("#067e92"),3)); pen.drawPolyline(line);
            const auto state = std::max(0, motion-1);
            pen.setBrush(QColor("#bd641a")); pen.drawEllipse(line.at(state % line.size()), 5,5);
            pen.end();
            render(pose_,map);
        }
        sensorStatus_->setText(QString("发布日志对应帧 · Camera %1  /  LiDAR %2  /  Radar %3").arg(cam).arg(lid).arg(radar));
    }
    void drawTopology(const QByteArray& observed)
    {
        struct Endpoints { QStringList publishers, subscribers; };
        QMap<QString,Endpoints> groups;
        for (const auto& row : observed.split('\n'))
        {
            const auto fields = row.split('\t');
            if (fields.size()!=5 || (fields[0]!="PUB" && fields[0]!="SUB")) continue;
            auto& edge = groups[QString::fromUtf8(fields[3])+"/"+QString::fromUtf8(fields[4])];
            auto& ends = fields[0]=="PUB" ? edge.publishers : edge.subscribers;
            ends.append(QString::fromUtf8(fields[2]));
        }
        if (groups.empty()) { graph_->setText("等待 RouDi 端口快照"); return; }
        QImage canvas(std::max(850,graph_->width()),std::max(165,35+int(groups.size())*19),QImage::Format_RGB32);
        canvas.fill(QColor("#e9f3f6"));
        QPainter painter(&canvas);
        painter.setPen(QColor("#164358"));
        painter.drawText(12,20,"发布端                         主题匹配 / RouDi                         订阅端");
        int y=40;
        for (auto i=groups.cbegin();i!=groups.cend();++i,y+=19)
        {
            const int center=canvas.width()/2;
            const auto left=i->publishers.join(", ");
            const auto right=i->subscribers.join(", ");
            painter.setPen(QColor("#238481"));
            if (!left.isEmpty() && !right.isEmpty())
            {
                painter.drawLine(center-95,y-5,center-55,y-5);
                painter.drawLine(center+70,y-5,center+105,y-5);
                painter.drawLine(center+105,y-5,center+99,y-9);
                painter.drawLine(center+105,y-5,center+99,y-1);
            }
            painter.setPen(QColor("#164358"));
            painter.drawText(12,y,left.isEmpty() ? "—" : left);
            painter.drawText(center-51,y,i.key().section('/',-1));
            painter.drawText(center+112,y,right.isEmpty() ? "—" : right);
        }
        painter.end();
        render(graph_,canvas);
    }
    QString actualWindow() const
    {
        qint64 latest = 0;
        QVector<QList<QByteArray>> rows;
        const auto data = read(path(current_,"trace-monitor.tsv"));
        for (const auto& line : data.right(140000).split('\n'))
        {
            auto fields = line.split('\t');
            if (fields.size() > 7 && fields[0]=="take" && fields[4]!="decision")
            {
                latest=std::max(latest,fields[1].toLongLong());
                rows.append(std::move(fields));
            }
        }
        QString output = "\n监控端最后一秒 · 同机单调时钟 · take 之前";
        for (const auto& stream : {"camera","lidar","radar","state"})
        {
            std::vector<double> samples;
            qint64 total=0;
            for (const auto& row : rows)
                if (row[4]==stream && row[1].toLongLong() >= latest-1000000000LL)
                {
                    samples.push_back(row[7].toDouble()/1e6);
                    total += row[6].toLongLong();
                }
            if (samples.empty()) continue;
            std::sort(samples.begin(),samples.end());
            const auto n = samples.size();
            output += QString("\n%1 · %2 条 · %3 MiB · P95 %4 ms / P99 %5 ms / max %6 ms")
                        .arg(stream).arg(n).arg(total/1048576.0,0,'f',2)
                        .arg(samples[static_cast<size_t>(std::ceil(.95*n))-1],0,'f',3)
                        .arg(samples[static_cast<size_t>(std::ceil(.99*n))-1],0,'f',3)
                        .arg(samples.back(),0,'f',3);
        }
        return output;
    }
    void updateView()
    {
        if (current_.isEmpty()) return;
        if (tabs_->currentIndex() == 0 && dataset_) visualize();
        auto view = [&](QPlainTextEdit* edit, const QString& filename) {
            const auto contents = QString::fromUtf8(read(path(current_,filename))).left(22000);
            if (contents != edit->toPlainText()) edit->setPlainText(contents);
        };
        const auto ports=read(path(current_,"ports.tsv"));
        topo_->setPlainText(QString::fromUtf8(read(path(current_,"discovery.tsv"))+ports));
        if (tabs_->currentIndex()==1) drawTopology(ports);
        view(queue_,"queues.tsv");
        flow_->setPlainText(QString::fromUtf8(read(path(current_,"throughput.tsv")))+actualWindow());
        view(proc_,"processes.tsv");
        view(system_,"system.tsv");
        view(maps_,"maps.tsv");

        const auto lines = read(path(current_,"pools.tsv")).trimmed().split('\n');
        pools_->setRowCount(std::max<qsizetype>(0, lines.size()-1));
        for (qsizetype row=1; row<lines.size(); ++row)
        {
            const auto columns = lines[row].split('\t');
            if (columns.size()!=6) continue;
            for (int col=0;col<5;++col)
                pools_->setItem(row-1,col,new QTableWidgetItem(QString::fromUtf8(columns[col+1])));
        }

        if (tabs_->currentIndex()==2)
        {
            QStringList lines;
            const auto folder = QDir(current_);
            for (const auto& name : folder.entryList({"trace-*.tsv"},QDir::Files))
            {
                auto tail = QString::fromUtf8(read(folder.filePath(name))).split('\n');
                while (tail.size()>5) tail.removeFirst();
                lines.append(name+"\n"+tail.join('\n'));
            }
            traces_->setPlainText(lines.join('\n'));
        }
        const auto raw = read(path(current_,"result.json"));
        if (!raw.isEmpty())
        {
            const auto result = QJsonDocument::fromJson(raw).object();
            report_->setPlainText(QString::fromUtf8(raw));
            drawBenchmark(result["runs"].toArray());
        }
        buttons();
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
        render(chart_,bitmap);
    }

    QString root_,binary_,runs_,manifest_,roudi_,mode_,current_,control_;
    QByteArray processOutput_;
    std::unique_ptr<drive::Dataset> dataset_;
    std::array<std::vector<drive::Event>,4> samplesByType_;
    std::array<int,4> lastFrames_{-1,-1,-1,-1};
    QProcess worker_;
    QTimer tick_;
    bool closing_ = false;
    QLabel *status_,*source_,*camera_,*lidar_,*radar_,*pose_,*sensorStatus_,*chart_,*graph_;
    QPushButton *pick_=nullptr,*replay_=nullptr,*stress_=nullptr,*pool_=nullptr,*bench_=nullptr,
        *stop_=nullptr,*folder_=nullptr,*refresh_=nullptr;
    QList<QPushButton*> controls_;
    QPlainTextEdit *topo_,*queue_,*flow_,*traces_,*maps_,*proc_,*system_,*report_,*logs_;
    QTableWidget* pools_;
    QListWidget* history_;
    QTabWidget* tabs_;
    QSpinBox *loops_,*bytes_,*hz_,*samples_,*peers_,*producers_,*delay_,*fifo_;
    QComboBox* qos_;
};
}
int main(int argc, char** argv)
{
    QApplication application(argc,argv);
    Dashboard workbench;
    workbench.show();
    return application.exec();
}
