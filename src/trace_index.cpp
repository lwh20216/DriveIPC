#include "trace_index.hpp"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QSet>
#include <algorithm>
#include <sys/stat.h>
#include <utility>

namespace console
{
namespace
{
constexpr qint64 WINDOW = 160000; // Bytes per producer, including incomplete lines.

bool parse(const QByteArray& line, TraceEvent& event)
{
    const auto fields = line.split('\t');
    if (fields.size() < 10 || fields[3].isEmpty() || fields[4].isEmpty()) return false;
    event.type = QString::fromUtf8(fields[0]);
    if (event.type != "publish" && event.type != "take" && event.type != "release" && event.type != "loan"
        && event.type != "loan_wait_ns" && event.type != "publish_done" && event.type != "loan_failed" && event.type != "recovered")
        return false;
    if (fields.size()>=13) event.crc=QString::fromUtf8(fields[12]);
    event.node = QString::fromUtf8(fields[3]);
    event.stream = QString::fromUtf8(fields[4]);
    auto number = [&](int column, quint64& out) {
        bool ok = false;
        out = fields[column].toULongLong(&ok);
        return ok;
    };
    return number(1, event.ns) && number(2, event.pid) && event.pid && number(5, event.sequence)
        && number(6, event.bytes) && number(7, event.value) && number(8, event.segment) && number(9, event.offset)
        && (fields.size() < 12 || number(11, event.utc));
}

bool samePayload(const TraceEvent& a, const TraceEvent& b)
{
    return a.segment == b.segment && a.offset == b.offset && a.bytes == b.bytes;
}
}

bool TraceIndex::File::update(const QString& path)
{
    QFile input(path);
    struct stat info {};
    if (!input.open(QIODevice::ReadOnly) || ::fstat(input.handle(), &info) != 0)
    {
        const bool hadRows = !rows.isEmpty();
        *this = {};
        return hadRows;
    }
    const qint64 end = info.st_size;
    const qint64 modified = info.st_mtim.tv_sec * 1000000000LL + info.st_mtim.tv_nsec;
    const bool replaced = device != info.st_dev || inode != info.st_ino || end < size
                       || (end == size && modified != modifiedNs);
    if (!replaced && end == size) return false;
    if (replaced) *this = {};

    // Never consume an unfinished line. If the writer outruns the window, inspect the
    // preceding byte so a record starting exactly on the boundary survives.
    const auto first = std::max<qint64>(0, end - WINDOW);
    const bool skipped = next < first;
    const qint64 start = skipped ? first - 1 : next;
    if (!input.seek(start)) return replaced;
    const QByteArray bytes = input.read(end - start);
    if (bytes.size() != end - start) return replaced;
    skippedRows |= skipped;
    device = info.st_dev;
    inode = info.st_ino;
    modifiedNs = modified;
    size = end;
    while (!rows.empty() && rows.front().begin < first) rows.removeFirst();
    qsizetype begin = 0;
    while (true)
    {
        const auto newline = bytes.indexOf('\n', begin);
        if (newline < 0) break;
        TraceEvent event;
        if (start + begin >= first && parse(bytes.mid(begin, newline - begin), event))
        {
            if (event.type=="publish") ++counts[event.stream];
            rows.append({start + begin, std::move(event)});
        }
        begin = newline + 1;
        next = start + begin;
    }
    return true;
}

QString TraceIndex::published(const QString& stream) const
{
    quint64 total=0;
    bool partial=false;
    for (const auto& file:files_)
    {
        total+=file.counts.value(stream);
        partial|=file.skippedRows;
    }
    return (partial ? "≥" : "")+QString::number(total);
}

void TraceIndex::select(const QString& directory)
{
    if (directory == directory_) return;
    directory_ = directory;
    files_.clear();
    events_.clear();
    matches_.clear();
    changed_ = true;
}

TraceEvent TraceIndex::publication(const QString& directory, const QString& stream)
{
    select(directory);
    if (directory.isEmpty()) return {};
    const QString name = "trace-pub-" + stream + ".tsv";
    auto& file = files_[name];
    if (file.update(QDir(directory).filePath(name))) changed_ = true;
    for (auto it = file.rows.crbegin(); it != file.rows.crend(); ++it)
        if (it->event.type == "publish_done" && it->event.stream == stream) return it->event;
    return {};
}

bool TraceIndex::refresh(const QString& path)
{
    select(path);
    const QFileInfo source(path);
    const bool single = !path.isEmpty() && source.isFile();
    const QDir folder = single ? source.dir() : QDir(path);
    QStringList names;
    if (single) names.append(source.fileName());
    else if (!path.isEmpty()) names = folder.entryList({"trace-*.tsv"}, QDir::Files);
    for (const auto& name : files_.keys())
        if (!names.contains(name)) { files_.remove(name); changed_ = true; }
    for (const auto& name : names)
        if (files_[name].update(folder.filePath(name))) changed_ = true;
    if (!changed_) return false;
    events_.clear();
    for (const auto& file : std::as_const(files_))
        for (const auto& row : file.rows) events_.append(row.event);
    ++revision_;
    changed_ = false;
    needMatches_ = true;
    return true;
}

const QList<ChunkTrace>& TraceIndex::fanout()
{
    if (!needMatches_) return matches_;
    needMatches_ = false;
    matches_.clear();
    // The supervisor assigns disjoint sequence ranges to publishers of the same stream.
    // Group by message first: the allocator may reuse an offset for the very next frame.
    using Key = QPair<QString, quint64>;
    QHash<Key, ChunkTrace> sent;
    QSet<Key> ambiguous;
    for (const auto& e : std::as_const(events_))
    {
        if (e.type != "publish") continue;
        const Key key{e.stream, e.sequence};
        if (!e.segment || sent.contains(key)) ambiguous.insert(key);
        sent[key].publish = e;
    }
    for (const auto& e : std::as_const(events_))
    {
        const Key key{e.stream, e.sequence};
        auto it = sent.find(key);
        if (it == sent.end()) continue;
        const auto& pub = it->publish;
        if (e.type == "take")
        {
            if (!samePayload(e, pub) || e.ns < pub.ns || e.crc!=pub.crc || e.utc!=pub.utc ||
                e.pid==pub.pid || it->readers.contains(e.pid)) ambiguous.insert(key);
            else it->readers.insert(e.pid, {e, 0});
        }
        else if (e.pid == pub.pid && e.node == pub.node)
        {
            if (e.type == "loan" && e.ns <= pub.ns && samePayload(e, pub)) it->loanNs = e.ns;
            if (e.type == "publish_done" && e.ns >= pub.ns)
            {
                if (!pub.crc.isEmpty() && (!samePayload(e,pub) || e.crc!=pub.crc || e.value!=e.ns-pub.ns))
                    ambiguous.insert(key);
                else it->doneNs = e.ns;
            }
        }
    }
    // Release is logged after destruction, when the address can no longer be dereferenced.
    for (const auto& e : std::as_const(events_))
    {
        if (e.type != "release") continue;
        const Key key{e.stream, e.sequence};
        auto it = sent.find(key);
        if (it == sent.end()) continue;
        auto reader = it->readers.find(e.pid);
        if (reader != it->readers.end() && reader->take.node == e.node && reader->take.ns <= e.ns
            && reader->take.bytes == e.bytes)
        {
            if (!reader->take.crc.isEmpty() && (e.crc!=reader->take.crc || e.utc!=reader->take.utc ||
                                                !samePayload(e,reader->take)))
                ambiguous.insert(key);
            else reader->releaseNs = e.ns;
        }
    }
    for (auto it = sent.cbegin(); it != sent.cend(); ++it)
        if (it->readers.size() >= 2 && !ambiguous.contains(it.key())) matches_.append(it.value());
    std::sort(matches_.begin(), matches_.end(), [](const auto& a, const auto& b) {
        return a.publish.ns > b.publish.ns;
    });
    return matches_;
}
} // namespace console
