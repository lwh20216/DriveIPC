#include "run_storage.hpp"
#include <QDir>
#include <QFileInfo>

namespace console
{
namespace
{
const QStringList snapshots{"scene.json","scene-history.jsonl","scene-history.index"};
const QString recording="capture.drive";

bool regular(const QFileInfo& file)
{
    return !file.isSymLink() && file.isFile();
}
bool eligible(const QDir& root,const QString& name)
{
    if (root.path().isEmpty() || QFileInfo(root.path()).isSymLink() || name.isEmpty()
        || name=="." || name==".." || name=="redis" || name.contains('/')) return false;
    const QFileInfo dir(root.filePath(name));
    return !dir.isSymLink() && dir.isDir() && regular(QFileInfo(dir.filePath()+"/result.json"));
}
bool protectedFile(const QString& path,const QString& openCapture)
{
    return !openCapture.isEmpty() && QFileInfo(path)==QFileInfo(openCapture);
}
}

QList<StoredRun> storedRuns(const QString& root,const QString& openCapture)
{
    QList<StoredRun> result;
    if (root.isEmpty()) return result;
    const QDir base(root);
    for (const auto& name : base.entryList(QDir::Dirs|QDir::NoDotAndDotDot,QDir::Name|QDir::Reversed))
    {
        if (!eligible(base,name)) continue;
        const QDir dir(base.filePath(name));
        StoredRun row{name};
        for (const auto& item:snapshots)
        {
            const QFileInfo file(dir.filePath(item));
            if (regular(file)) row.snapshots+=file.size();
        }
        const QFileInfo file(dir.filePath(recording));
        if (regular(file))
        {
            row.recording=file.size();
            row.inUse=protectedFile(file.filePath(),openCapture);
        }
        if (row.snapshots || row.recording) result.append(row);
    }
    return result;
}

QStringList removeRunFiles(const QString& root,const QString& openCapture,const QString& name,
                           bool clearSnapshots,bool clearRecording)
{
    QDir base(root);
    if (root.isEmpty() || !eligible(base,name)) return {name};
    QDir dir(base.filePath(name));
    QStringList files,errors;
    if (clearSnapshots) files=snapshots;
    if (clearRecording) files.append(recording);
    for (const auto& item:files)
    {
        const QFileInfo file(dir.filePath(item));
        if (!file.exists() && !file.isSymLink()) continue;
        if (!regular(file) || protectedFile(file.filePath(),openCapture) || !QFile::remove(file.filePath()))
            errors.append(file.filePath());
    }
    return errors;
}
}
