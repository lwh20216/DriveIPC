#include "console_views.hpp"
#include "run_storage.hpp"
#include "bev_view.hpp"
#include <QPushButton>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QBuffer>
#include <QTabWidget>
#include <QSpinBox>
#include "theme.hpp"
#include "telemetry_table.hpp"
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

void exerciseComparison()
{
    QTemporaryDir dir;
    QWidget parent;
    for (int n:{1,2})
    {
        const auto path=dir.filePath(QString::number(n));
        check(QDir().mkpath(path),"create comparison fixture");
        const auto config=n==1 ? QJsonObject{} : QJsonObject{{"sync","indexed"},{"batch",8}};
        const QJsonObject result{{"scenario","replay"},{"status","passed"},{"config",config},
            {"perception",QJsonObject{{"lidar_to_decision_p95_ns",n*1000000}}}};
        write(path+"/result.json",QJsonDocument(result).toJson());
    }
    console::compareReplays(&parent,dir.path(),dir.filePath("2"));
    auto* dialog=parent.findChild<QDialog*>("replayComparison");
    check(dialog && dialog->isVisible(),"comparison opens");
    auto* table=dialog->findChild<QTableWidget*>();
    check(table && table->item(1,1)->text()=="strict" && table->item(1,2)->text()=="indexed" &&
          table->item(6,1)->text()=="1.00" && table->item(6,2)->text()=="2.00","legacy and new replay metrics");
    const auto pickers=dialog->findChildren<QComboBox*>();
    check(pickers.size()==2,"two replay selectors");
    pickers[1]->setCurrentIndex(pickers[0]->currentIndex());
    check(!table->rowCount(),"do not compare a run with itself");
    dialog->close();
}

void exerciseBev(const QTemporaryDir& dir)
{
    console::SubscriberPanel panel;
    auto* status=panel.findChild<QLabel*>("sceneStatus");
    check(status && status->text().contains("等待"),"empty scene has no PID or stream count");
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
    check(status->text().contains("5 / 6"),"missing decision is not an observed stream");
    check(panel.sourceStamp(0)==1000100 && panel.sourceStamp(1)==1000000 && panel.sourceStamp(2)==2990000,"loop time maps to original camera");
    check(key && timing && key->text().contains("红点") && timing->text().contains("-10.0 ms"),
          "compensated radar is eligible for the overlay");
    const auto aligned=QByteArray(valid).replace("\"history\":","\"speed\":18,\"utc_us\":3300000,\"history\":")
        .replace("\"ego\":","\"speed\":10,\"pose_before_us\":2999000,\"pose_after_us\":3004000,\"ego\":");
    write(path,aligned);
    panel.refresh(dir.path(),true);
    auto* speed=panel.findChild<QLabel*>("alignedSpeed");
    check(speed && speed->text()=="36.0 km/h" && speed->toolTip().contains("64.8 km/h")
          && panel.sourceStamp(3)==2999000,"display fused speed and preserve latest pose separately");
    write(path,QByteArray(aligned).replace("\"seq\":5,\"utc_us\":3000000","\"seq\":6,\"utc_us\":3000000"));
    panel.refresh(dir.path(),true);
    check(speed->text()=="—","do not display a speed from a different cloud");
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
    auto* original=canvas->parentWidget();
    expand->click();
    QApplication::processEvents();
    auto* dialog=panel.findChild<QDialog*>();
    check(dialog && dialog->isVisible() && !dialog->isModal() && canvas->parentWidget()==original,
          "independent nonmodal BEV, original canvas stays docked");
    auto* range=panel.findChild<QComboBox*>("bevRange");
    auto* expandedRange=dialog->findChild<QComboBox*>("expandedRange");
    check(range && expandedRange,"expanded BEV range combo exists");
    QPushButton* mainBtn=nullptr;
    QPushButton* expBtn=nullptr;
    for (auto* b:panel.findChildren<QPushButton*>())
        if (b->text()=="聚类框" && !dialog->isAncestorOf(b)) { mainBtn=b; break; }
    for (auto* b:dialog->findChildren<QPushButton*>())
        if (b->text()=="聚类框") { expBtn=b; break; }
    check(mainBtn && expBtn,"layer toggle buttons exist in main and expanded views");
    const bool wasChecked=mainBtn->isChecked();
    expBtn->click();
    check(mainBtn->isChecked()==!wasChecked && expBtn->isChecked()==!wasChecked,"expanded layer toggle syncs main panel");
    expandedRange->setCurrentIndex(2);
    check(range->currentIndex()==2,"expanded range syncs main panel");
    check(!dialog->grab().isNull(),"render expanded BEV with 100m range");
    expBtn->click();
    expandedRange->setCurrentIndex(1);
    dialog->reject();
    auto* bev=static_cast<console::BevView*>(canvas);
    const auto before=bev->projection();
    const QPointF cursor(58,85);
    const auto anchor=before.inverted().map(cursor);
    QWheelEvent wheel(cursor,cursor,{},QPoint(0,120),Qt::NoButton,Qt::NoModifier,Qt::NoScrollPhase,false);
    QApplication::sendEvent(bev,&wheel);
    check(bev->projection()!=before && QLineF(bev->projection().map(anchor),cursor).length()<.001,"cursor zoom");
    const auto mouse=[&](QEvent::Type event,QPointF pos){
        QMouseEvent move(event,pos,pos,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(bev,&move);
    };
    mouse(QEvent::MouseButtonPress,cursor);
    mouse(QEvent::MouseMove,cursor+QPointF(17,5));
    mouse(QEvent::MouseButtonRelease,cursor);
    check(QLineF(bev->projection().map(anchor),cursor+QPointF(17,5)).length()<.001,"drag pan");
    mouse(QEvent::MouseButtonDblClick,cursor);
    check(bev->projection()==before,"double click reset");
    range->setCurrentIndex(0);
    check(bev->projection()!=before,"range change");
    check(!bev->grab().isNull(),"render 30m BEV");

    QImage color(32,24,QImage::Format_RGB32);
    color.fill(QColor("#e61b49"));
    QByteArray bytes;
    QBuffer buffer(&bytes);
    check(buffer.open(QIODevice::WriteOnly) && color.save(&buffer,"JPEG"),"encode fixture");
    const auto refreshPreview=[&](QByteArray preview) {
        auto frame=QByteArray(valid).replace("\"vision\":{","\"vision\":{\"thumbnail\":"+preview+",");
        write(path,frame);
        panel.refresh(dir.path(),true);
        const auto image=panel.findChild<QWidget*>("visionCanvas")->grab().toImage();
        return image.pixelColor(image.rect().center());
    };
    const auto pixel=refreshPreview("{\"w\":32,\"h\":24,\"jpeg_b64\":\""+bytes.toBase64()+"\"}");
    check(pixel.red()>200 && pixel.green()<60,"decode RGB JPEG preview");
    const auto gray=refreshPreview(R"({"w":2,"h":1,"gray_hex":"9090"})");
    check(gray.red()==144 && gray.green()==144,"legacy gray preview");
    check(refreshPreview(R"({"w":2,"h":1,"jpeg_b64":"!"})")!=gray,"invalid preview clears previous frame");
    auto streams=console::object(valid)["streams"].toObject();
    auto tracks=streams["tracks"].toObject();
    tracks["camera_fov"]=QJsonArray{.4,0,.7,-.7};
    tracks["objects"]=QJsonArray{QJsonObject{{"x",3},{"y",4},{"yaw",.25},{"id",19},{"l",4},{"w",2},
        {"flags",4},{"class","car"},{"detection_index",0}}};
    streams["tracks"]=tracks;
    auto vision=streams["vision"].toObject();
    vision["image_w"]=32;
    vision["image_h"]=24;
    vision["thumbnail"]=QJsonObject{{"w",32},{"h",24},{"jpeg_b64",QString::fromLatin1(bytes.toBase64())}};
    vision["detections"]=QJsonArray{QJsonObject{{"class","car"},{"left",4},{"top",3},{"right",16},{"bottom",17},{"score",.91}}};
    auto update=[&]{
        streams["vision"]=vision;
        write(path,QJsonDocument(QJsonObject{{"streams",streams}}).toJson());
        panel.refresh(dir.path(),true);
    };
    update();
    auto* preview=panel.findChild<QWidget*>("visionCanvas");
    check(bev->hasFov() && preview->toolTip().contains("#19 5.0m"),"distance and calibrated field require match");
    vision["utc_us"]=3000500;
    update();
    check(!bev->hasFov() && !preview->toolTip().contains("#19"),"no association on expired camera sample");
    panel.showRaw();
    check(!panel.grab().isNull(),"render snapshot");
}

void exerciseTelemetry()
{
    QTemporaryDir dir;
    check(dir.isValid(),"telemetry run");
    const auto ports=dir.filePath("ports.tsv");
    const QByteArray header="direction\tindex_or_id\truntime\tinstance\tstream\n";
    const QByteArray port="PUB\t17\tdrv-pub-lidar-1\ttest\tlidar\n";
    write(ports,header+port);
    console::RawTelemetry raw({{"ports","ports.tsv"}});
    raw.refresh(dir.path(),true);
    auto* model=raw.findChild<QTableView*>("rawTelemetryTable")->model();
    int resets=0;
    QObject::connect(model,&QAbstractItemModel::modelReset,&raw,[&]{++resets;});
    raw.refresh(dir.path(),true);
    check(resets==0,"unchanged table is cached");
    QSaveFile changed(ports);
    check(changed.open(QIODevice::WriteOnly) && changed.write(header+QByteArray(port).replace("17","18"))>0 &&
          changed.commit(),"atomic replacement");
    raw.refresh(dir.path(),true);
    check(model->index(0,1).data().toString()=="18","same-size raw TSV refresh");
    write(ports,"SUB\t21\tdrv-cloud-2\ttest\tlidar\nSUB\t22\tdrv-monitor-3\ttest\tlidar\n",QIODevice::Append);
    write(dir.filePath("playback.tsv"),"0\t0\t1000\t1\t1\t1\t2\t1\t1\n");
    QByteArray log;
    for (int i=1;i<=67;++i)
    {
        const auto seq=QByteArray::number(i);
        log+="publish\t100\t1\tpub-lidar\tlidar\t"+seq+"\t32\t0\t2\t64\n";
        log+="take\t110\t2\tcloud\tlidar\t"+seq+"\t32\t0\t2\t64\n";
        log+="take\t120\t3\tmonitor\tlidar\t"+seq+"\t32\t0\t2\t64\n";
    }
    write(dir.filePath("trace-batch.tsv"),log);
    console::TraceIndex index;
    console::TelemetryPanel topology(console::TelemetryPanel::Page::Topology,index);
    topology.resize(650,830);
    topology.refresh(dir.path(),true);
    topology.show();
    QApplication::processEvents();
    auto* table=topology.findChild<QTableWidget*>("routeTable");
    check(table && table->rowCount()==1 && table->item(0,2)->text()=="67" && table->item(0,4)->text()=="67",
          "paused rate window and total");
    auto* graph=topology.findChild<QWidget*>("routeGraph");
    check(graph && !graph->grab().isNull(),"draw observed DAG");
    const QPointF point(20+(graph->width()-40)*.375,graph->height()*.202);
    QMouseEvent click(QEvent::MouseButtonPress,point,point,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(graph,&click);
    check(topology.findChild<QLabel*>("routeDetails")->text().contains("cloud #21") && table->currentRow()==0,
          "graph click selects a port and topic row");
    console::TelemetryPanel memory(console::TelemetryPanel::Page::Memory,index);
    memory.refresh(dir.path(),true);
    auto* page=memory.findChild<QSpinBox*>("chunkPage");
    auto* chunks=memory.findChild<QTableWidget*>("chunkTable");
    check(page && page->maximum()==2 && chunks->rowCount()==64,"page past twelve records");
    page->setValue(2);
    check(chunks->rowCount()==3,"reach last matching sample");
    check(graph->minimumWidth()<=320,"compact route graph min width");
    topology.resize(360,700);
    memory.resize(360,700);
    check(!topology.grab().isNull() && !memory.grab().isNull(),"narrow monitoring panel render");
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
    check(view && view->findChild<QWidget*>("chunkGantt") && timeline && timeline->rowCount() == 7 && timeline->item(0,0)->text() == "-1.000"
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
    console::applyTheme(app);
    try
    {
        QTemporaryDir dir;
        check(dir.isValid(), "temporary directory");
        exercise(dir);
        exerciseStorage(dir);
        exerciseTelemetry();
        exerciseBev(dir);
        exerciseComparison();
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
