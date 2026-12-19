#pragma once

#include "drive/core.hpp"
#include "trace_index.hpp"
#include "file_stamp.hpp"
#include <QByteArray>
#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QLabel>
#include <QList>
#include <QWidget>
#include <array>
#include <vector>

class QDialog;
class QPlainTextEdit;
class QPushButton;
class QSlider;
class QTabWidget;
class QTableWidget;
class QVBoxLayout;
class QCheckBox;
class QComboBox;
class QSpinBox;

namespace console
{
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
    void refresh(const QString& directory, bool active, quint64 start=0, quint64 period=0);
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
    QDialog* large_;
    BevView* expanded_;
    struct Snapshot { quint64 time; qint64 offset; };
    QList<Snapshot> snapshots_;
    int shownSnapshot_=-1;
    bool historyLoaded_ = false;
    bool active_ = false;
    QTabWidget* tabs_;
    BevView *scene_, *radarView_;
    QLabel* clock_;
    QLabel* legend_;
    QLabel* timing_;
    QLabel* vision_;
    QLabel* cloud_;
    QLabel* radar_;
    QLabel* pose_;
    QLabel* decision_;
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
    void refresh(const QString& folder, bool active);

  private:
    void overview(const QString& folder, bool active);
    void rawView(const QString& folder, bool active);
    void topology(const QString& folder, bool active);
    void memory(const QString& folder, bool active);
    void resources(const QString& folder, bool active);

    void showChunk(int row);

    Page page_;
    TraceIndex& traces_;
    QList<ChunkTrace> displayed_;
    QComboBox* filter_ = nullptr;
    QPushButton* recent_ = nullptr;
    QString folder_;
    bool active_ = false;
    QTabWidget* tabs_;
    QList<QPair<QString,QString>> files_;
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
