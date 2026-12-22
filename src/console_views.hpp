#pragma once

#include "drive/core.hpp"
#include "trace_index.hpp"
#include "file_stamp.hpp"
#include <QBoxLayout>
#include <QByteArray>
#include <QJsonArray>
#include <QJsonObject>
#include <QLabel>
#include <QList>
#include <QWidget>
#include <array>
#include <type_traits>
#include <utility>

class QDialog;
class QPlainTextEdit;
class QPushButton;
class QTabWidget;
class QTableWidget;
class QTableView;
class QComboBox;
class QSpinBox;

namespace console
{
template<class T>
T* add(QBoxLayout* layout,T* child,int stretch=0)
{
    if constexpr (std::is_base_of_v<QLayout,T>) layout->addLayout(child,stretch);
    else layout->addWidget(child,stretch);
    return child;
}
QLabel* paragraph(QBoxLayout* parent,const QString& text={});
QVBoxLayout* tabPage(QTabWidget* tabs,const QString& name);
void configureTable(QTableView* view);
void compareReplays(QWidget* parent,const QString& runs,const QString& current);

using Rows = QList<QStringList>;
QByteArray readFile(const QString& file);
QString fileIn(const QString& folder, const QString& file);
Rows rows(const QByteArray& data);
QJsonObject object(const QByteArray& data);
QString portName(const QString& runtime);
QString topicName(const QString& stream);
void setupChunkTimeline(QDialog* window, const ChunkTrace& sample);
QString byteSize(double bytes);

class RawTelemetry;
class RouteView;
class Trends;
class BevView;
class VisionView;

class SubscriberPanel final : public QWidget
{
  public:
    explicit SubscriberPanel(QWidget* parent = nullptr);
    void refresh(const QString& directory, bool active, quint64 start=0, quint64 period=0,bool defer=false);
    quint64 sourceStamp(size_t stream) const { return sourceStamps_.at(stream); }
    void seekArchive(double position);
    void seekTime(quint64 utc);
    void showRaw();

  private:
    quint64 sourceTime(quint64 stamp) const;
    quint64 start_=0, period_=0;
    std::array<quint64,4> sourceStamps_{};
    void display(const QByteArray& row);
    void selectHistory(int index);
    void indexHistory();
    QString current_;
    void render();
    QJsonObject latest_;
    FileStamp stamp_;
    std::array<bool,4> rendered_{};
    bool defer_=false;
    QDialog* large_;
    BevView* expanded_;
    struct Snapshot { quint64 time; qint64 offset; };
    QList<Snapshot> snapshots_;
    int shownSnapshot_=-1;
    bool historyLoaded_ = false;
    bool active_ = false;
    QTabWidget* tabs_;
    BevView *scene_, *radarView_;
    QLabel *clock_, *legend_, *timing_;
    QLabel *vision_, *cloud_, *radar_, *pose_, *decision_;
    VisionView* thumbnail_;
    QLabel *targetStatus_, *radarStatus_;
    QTableWidget* targets_;
    QLabel* timeline_;
    QPlainTextEdit* raw_;
};

class TelemetryPanel final : public QWidget
{
  public:
    enum class Page { Topology, Memory, Resources };
    TelemetryPanel(Page page, TraceIndex& traces, QWidget* parent = nullptr);
    void refresh(const QString& folder,bool active,bool force=false);

  private:
    void topology();
    void memory();
    void resources();
    void showEvidence(const QList<ChunkTrace>& matches);
    void showMappings();
    void showChunk(int row);

    Page page_;
    TraceIndex& traces_;
    QList<ChunkTrace> displayed_;
    QComboBox* filter_ = nullptr;
    QPushButton* recent_ = nullptr;
    QString folder_;
    bool active_ = false;
    QTabWidget* tabs_;
    QTabWidget* details_=nullptr;
    QHash<QString,FileStamp> stamps_;
    QHash<QString,Rows> tables_;
    QJsonObject result_;
    quint64 revision_=0;
    bool paused_=false;
    QLabel* stamp_;
    QLabel* message_;
    QLabel* summary_[3];
    QTableWidget* primary_;
    QTableWidget* secondary_ = nullptr;
    QTableWidget* mappings_ = nullptr;
    RouteView* route_ = nullptr;
    Trends* trends_ = nullptr;
    QString focus_;
    QLabel* detail_ = nullptr;
    QSpinBox* chunkPage_ = nullptr;
    RawTelemetry* raw_;
};
} // namespace console
