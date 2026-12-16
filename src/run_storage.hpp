#pragma once

#include <QStringList>
#include <QList>

namespace console
{
struct StoredRun
{
    QString name;
    qint64 snapshots=0, recording=0;
    bool inUse=false;
};

QList<StoredRun> storedRuns(const QString& root,const QString& openCapture);
// A selection is local to a completed run and never includes source data or logs.
QStringList removeRunFiles(const QString& root,const QString& openCapture,const QString& name,
                           bool snapshots,bool recording);
}
