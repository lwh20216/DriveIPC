#pragma once

#include "drive/core.hpp"
#include <QByteArray>
#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QLabel>
#include <QList>
#include <QWidget>
#include <vector>

class QPlainTextEdit;
class QSlider;
class QTabWidget;
class QTableWidget;
class QVBoxLayout;
class QCheckBox;
class QComboBox;

namespace console
{
using Rows = QList<QStringList>;
QByteArray readFile(const QString& file);
QString fileIn(const QString& folder, const QString& file);
Rows rows(const QByteArray& data);
QJsonObject object(const QByteArray& data);
QString portName(const QString& runtime);
QString topicName(const QString& stream);
QString byteSize(double bytes);
QImage radarImage(const QByteArray& packet);

class RoadView;
class RouteView;
class SrView;

class SubscriberPanel final : public QWidget
{
  public:
    explicit SubscriberPanel(QWidget* parent = nullptr);
    void loadDataset(const QString& manifest, const std::vector<drive::Event>& states);
    void refresh(const QString& directory, bool active);
    void seekArchive(double position);
    void selectLayer(const QString& layer);
    void showRaw();

  private:
    void display(const QByteArray& row);
    void selectHistory(int index);
    bool measuredPose(quint64 time,drive::Vehicle& pose) const;
    QJsonArray referenceObjects(quint64 time,quint64& gap) const;
    QString current_;
    QByteArray latest_;
    QJsonArray annotations_;
    struct TimedPose { quint64 time; drive::Vehicle data; };
    std::vector<TimedPose> states_;
    QList<QByteArray> snapshots_;
    bool historyLoaded_ = false;
    bool active_ = false;
    QTabWidget* tabs_;
    RoadView* road_;
    SrView* scene_;
    QLabel* clock_;
    QLabel* legend_;
    QLabel* timing_;
    QLabel* vision_;
    QLabel* cloud_;
    QLabel* radar_;
    QLabel* pose_;
    QLabel* decision_;
    QLabel* thumbnail_;
    QCheckBox* showLabels_;
    QComboBox* layers_;
    QSlider* slider_;
    QLabel* timeline_;
    QPlainTextEdit* raw_;
};

class TelemetryPanel final : public QWidget
{
  public:
    enum class Page { Topology, Memory, Resources };
    explicit TelemetryPanel(Page page, QWidget* parent = nullptr);
    void refresh(const QString& folder, bool active);

  private:
    void overview(const QString& folder, bool active);
    void rawView(const QString& folder, bool active);
    void topology(const QString& folder, bool active);
    void memory(const QString& folder, bool active);
    void resources(const QString& folder, bool active);

    Page page_;
    QString folder_;
    bool active_ = false;
    QTabWidget* tabs_;
    QComboBox* source_;
    QList<QPair<QString,QString>> files_;
    QLabel* stamp_;
    QLabel* message_;
    QLabel* summary_[3];
    QTableWidget* primary_;
    QTableWidget* secondary_ = nullptr;
    QTableWidget* mappings_ = nullptr;
    RouteView* route_ = nullptr;
    QPlainTextEdit* raw_;
};
} // namespace console
