#include "console_views.hpp"
#include "run_storage.hpp"
#include "bev_view.hpp"
#include <QPushButton>
#include <QTimer>
#include <QApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QJsonDocument>
#include <cstring>
#include <QDialog>
#include <QFile>
#include <QSaveFile>
#include <QTableWidget>
#include <QTemporaryDir>
#include <iostream>
#include <stdexcept>

namespace
{
void check(bool good, const char* message)
{
    if (!good) throw std::runtime_error(message);
}

void write(const QString& path, const QByteArray& data, QIODevice::OpenMode mode = QIODevice::Truncate)
{
    QFile f(path);
    check(f.open(QIODevice::WriteOnly | mode) && f.write(data) == data.size(), "write fixture");
}

void exerciseStorage(const QTemporaryDir& dir)
{
    const QDir base(dir.path());
    check(base.mkdir("saved") && base.mkdir("pending"),"storage test directories");
    const auto saved=dir.filePath("saved/");
    write(saved+"result.json","{}");
    write(saved+"scene.json","first");
    write(saved+"scene-history.index","xyz");
    write(saved+"scene-history.jsonl","abc");
    write(saved+"capture.drive","video");
    write(saved+"trace-camera.tsv","trace");
    write(dir.filePath("pending/capture.drive"),"still recording");
    check(QFile::link(saved,dir.filePath("shortcut")),"symlink fixture");
    auto recordings=console::storedRuns(dir.path(),saved+"capture.drive");
    check(recordings.size()==1 && recordings[0].recording==5 && recordings[0].snapshots==11 && recordings[0].inUse,
          "inventory only completed runs");
    check(!console::removeRunFiles(dir.path(),saved+"capture.drive","saved",false,true).empty(),"protect current capture");
    check(!console::removeRunFiles(dir.path(),{},"shortcut",true,true).empty(),"reject linked directory");
    check(!console::removeRunFiles(dir.path(),{},"../saved",true,true).empty(),"reject traversal");
    check(console::removeRunFiles(dir.path(),{},"saved",true,false).empty(),"delete snapshots");
    check(!QFile::exists(saved+"scene.json") && !QFile::exists(saved+"scene-history.index") &&
          !QFile::exists(saved+"scene-history.jsonl") && QFile::exists(saved+"capture.drive"),"preserve recording");
    check(console::removeRunFiles(dir.path(),{},"saved",false,true).empty(),"delete recording");
    check(!QFile::exists(saved+"capture.drive") && QFile::exists(saved+"trace-camera.tsv")
          && QFile::exists(saved+"result.json") && QFile::exists(dir.filePath("pending/capture.drive")),"preserve other files");
}

void exerciseBev(const QTemporaryDir& dir)
{
    console::SubscriberPanel panel;
    auto* key=panel.findChild<QLabel*>("bevLegend");
    auto* timing=panel.findChild<QLabel*>("bevTiming");
    const auto path=dir.filePath("scene.json");
    const QByteArray valid=R"({"schema":3,"streams":{
        "cloud":{"seq":5,"utc_us":3000000,"point_format":"xyzi","points":[[8,2,1,60]]},
        "pose":{"history":[[-2,0],[0,0]]},
        "radar_summary":{"utc_us":2990000,"calibrated":true,"points":[[8,2,0,0.95]]},
        "vision":{"utc_us":3000100},
        "tracks":{"utc_us":3000000,"camera_us":3000100,"seq":5,"pose_valid":true,
                  "ego":[0,0,0],"radar_us":2990000,"radar_pose":[-1,0,0],"objects":[]}}})";
    write(path,valid);
    panel.refresh(dir.path(),true,1000000,2000000);
    check(panel.sourceStamp(0)==1000100 && panel.sourceStamp(1)==1000000 && panel.sourceStamp(2)==2990000,"loop time maps to original camera");
    check(key && timing && key->text().contains("红点") && timing->text().contains("-10.0 ms"),
          "compensated radar is eligible for the overlay");
    write(path,QByteArray(valid).replace("2990000,\"calibrated","2980000,\"calibrated"));
    panel.refresh(dir.path(),true);
    check(!key->text().contains("红点") && timing->text().contains("未叠加"),"reject wrong radar stamp");
    write(path,QByteArray(valid).replace("radar_pose","missing_pose"));
    panel.refresh(dir.path(),true);
    check(!key->text().contains("红点"),"never invent a pose for the radar layer");
    panel.resize(900,600);
    check(!panel.grab().isNull(),"render measured points");
    auto* expand=panel.findChild<QPushButton*>("bevExpand");
    check(expand,"BEV full screen button");
    auto* canvas=panel.findChild<QWidget*>("bevCanvas");
    bool expanded=false;
    QTimer::singleShot(0,[&] {
        if (auto* dialog=qobject_cast<QDialog*>(QApplication::activeModalWidget()))
        {
            expanded=canvas && canvas->window()==dialog;
            dialog->reject();
        }
    });
    expand->click();
    check(expanded && panel.isAncestorOf(canvas),"return BEV canvas from full screen");
    panel.showRaw();
    check(!panel.grab().isNull(),"render snapshot");
}

void exercise(const QTemporaryDir& dir)
{
    const auto pub = dir.filePath("trace-pub-lidar.tsv");
    const auto cloud = dir.filePath("trace-cloud.tsv");
    const auto monitor = dir.filePath("trace-monitor.tsv");
    // File order differs from event order. Keep one row incomplete until the next refresh.
    const QByteArray sent =
        "loan\t1000\t1\tpub-lidar\tlidar\t7\t48\t0\t2\t64\n"
        "publish\t2000\t1\tpub-lidar\tlidar\t7\t48\t1990\t2\t64\n"
        "publish_done\t4000\t1\tpub-lidar\tlidar\t7\t48\t2010\t0\t0\t0\t123456\n";
    write(pub, sent);
    write(cloud, "take\t3000\t2\tcloud\tlidar\t7\t48\t1010\t2\t64\n"
                 "release\t6000\t2\tcloud\tlidar\t7\t48\t0\t0\t0\n");
    const QByteArray take = "take\t5000\t3\tmonitor\tlidar\t7\t48\t3010\t2\t64";
    write(monitor, take);
    console::TraceIndex index;
    check(index.publication(dir.path(), "lidar").utc == 123456, "locate published frame");
    check(index.refresh(dir.path()) && index.fanout().empty(), "ignore incomplete record");
    check(!index.refresh(dir.path()), "unchanged files must not be reparsed");
    write(monitor, "\nrelease\t7000\t4\tmonitor\tlidar\t7\t48\t0\t0\t0\n", QIODevice::Append);
    check(index.refresh(dir.path()) && index.fanout().size() == 1, "join a split row once");
    const auto first = index.fanout().front();
    check(first.loanNs == 1000 && first.doneNs == 4000, "publisher boundaries");
    check(first.readers.size() == 2 && first.readers[2].releaseNs == 6000
          && !first.readers[3].releaseNs, "release must come from the same PID");
    write(monitor, "release\t9000\t3\tmonitor\tlidar\t7\t48\t0\t0\t0\n", QIODevice::Append);

    console::TelemetryPanel panel(console::TelemetryPanel::Page::Memory, index);
    panel.refresh(dir.path(), false);
    auto* table = panel.findChild<QTableWidget*>("chunkTable");
    auto* filter = panel.findChild<QComboBox*>("chunkFilter");
    check(filter && table && table->rowCount() == 1 && table->item(0,3)->text().startsWith("2 / 2"), "fanout table");
    filter->setCurrentIndex(filter->findData("camera"));
    check(table->rowCount() == 0, "filter other streams");
    filter->setCurrentIndex(filter->findData("lidar"));
    check(table->rowCount() == 1, "restore lidar evidence");
    table->cellActivated(0, 0);
    auto* view = panel.findChild<QDialog*>("chunkDetails");
    auto* timeline = panel.findChild<QTableWidget*>("chunkEvents");
    check(view && timeline && timeline->rowCount() == 7 && timeline->item(0,0)->text() == "-1.000"
          && timeline->item(2,1)->text() == "take" && timeline->item(3,1)->text() == "publish_done"
          && timeline->item(6,4)->text().contains("4.000"), "chronological snapshot with relative times");

    write(monitor, take + "\n"); // truncate
    panel.refresh(dir.path(), true);
    check(table->item(0,3)->text().startsWith("1 / 2") && timeline->rowCount() == 7, "stable open snapshot");
    view->close();

    QSaveFile replacement(monitor);
    const auto wrong = take.left(take.size() - 2) + "65\n";
    check(replacement.open(QIODevice::WriteOnly) && replacement.write(wrong) == wrong.size()
          && replacement.commit(), "replace file without changing its size");
    check(index.refresh(dir.path()) && index.fanout().empty(), "same sequence, different offset");
    write(monitor, take + "\n");
    write(pub, "publish\t12000\t1\tpub-lidar\tlidar\t8\t48\t0\t2\t64\n", QIODevice::Append);
    index.refresh(dir.path());
    check(index.fanout().size() == 1 && index.fanout().front().publish.sequence == 7, "offset reuse");
    write(pub, sent, QIODevice::Append);
    check(index.refresh(dir.path()) && index.fanout().empty(), "ambiguous publication");
    write(pub, QByteArray(160256, 'x') + "\n" + sent);
    check(index.refresh(dir.path()) && index.fanout().size() == 1, "bounded tail after skipped data");
    check(QFile::remove(monitor) && index.refresh(dir.path()) && index.fanout().empty(), "remove stale node");
    check(index.refresh({}) && index.events().empty(), "clear previous run");
}
}

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    try
    {
        QTemporaryDir dir;
        check(dir.isValid(), "temporary directory");
        exercise(dir);
        exerciseStorage(dir);
        exerciseBev(dir);
        check(argc == 2, "missing sample trace");
        console::TraceIndex archive;
        check(archive.refresh(QString::fromLocal8Bit(argv[1])), "read exported trace");
        const auto& messages = archive.fanout();
        check(messages.size() == 4, "lidar, cloud, tracks and decision use separate chunks");
        const auto& lidar = messages.back();
        check(lidar.publish.stream == "lidar" && lidar.publish.sequence == 196
              && lidar.readers.size() == 3, "join three readers from one file");
        QDialog window;
        console::setupChunkTimeline(&window, lidar);
        auto* events = window.findChild<QTableWidget*>("chunkEvents");
        check(events && events->rowCount() == 9 && !lidar.publish.crc.isEmpty() && lidar.doneNs>=lidar.publish.ns,
              "render the archived monitor lifetime");
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
