#pragma once

#include <QList>
#include <QMap>
#include <QString>

namespace console
{
// An application event, not an iceoryx reference count. All times except utc are monotonic ns.
struct TraceEvent
{
    QString type, node, stream, crc;
    quint64 ns = 0, pid = 0, sequence = 0, bytes = 0, value = 0, segment = 0, offset = 0, utc = 0;
};

struct ReaderTrace
{
    TraceEvent take;
    quint64 releaseNs = 0;
};

struct ChunkTrace
{
    TraceEvent publish;
    quint64 loanNs = 0, doneNs = 0;
    QMap<quint64, ReaderTrace> readers; // One participant per PID, including after a restart.
};

// Shared by the publisher preview and both IPC pages. The raw table owns a separate full-file index.
class TraceIndex
{
  public:
    TraceEvent publication(const QString& directory, const QString& stream);
    // Read a run directory or one exported TSV with events from multiple processes.
    bool refresh(const QString& path);
    quint64 revision() const { return revision_; }
    const QList<TraceEvent>& events() const { return events_; }
    const QList<ChunkTrace>& fanout();
    QString published(const QString& stream) const;

  private:
    struct File
    {
        quint64 device = 0, inode = 0;
        qint64 size = 0, modifiedNs = 0, next = 0;
        struct Row { qint64 begin; TraceEvent event; };
        QList<Row> rows;
        QMap<QString,quint64> counts;
        bool skippedRows=false;
        bool update(const QString& path);
    };
    void select(const QString& directory);
    QString directory_;
    QMap<QString, File> files_;
    QList<TraceEvent> events_;
    QList<ChunkTrace> matches_;
    quint64 revision_ = 0;
    bool changed_ = false, needMatches_ = false;
};
} // namespace console
