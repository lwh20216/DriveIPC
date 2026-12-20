#pragma once

#include <QFile>
#include <sys/stat.h>

namespace console
{
// Check the open handle so a rename between stat and open cannot poison the cache.
struct FileStamp
{
    dev_t device{};
    ino_t inode{};
    off_t size=-1;
    timespec modified{};
    // A missing file clears its previous value once (e.g. when changing runs).
    template<class Consume>
    bool refresh(const QString& path,Consume consume,qint64 tail=0)
    {
        QFile file(path);
        if (!path.isEmpty() && file.open(QIODevice::ReadOnly))
        {
            if (!changed(file)) return false;
            if (tail && file.size()>tail) { file.seek(file.size()-tail); file.readLine(); }
            consume(file.readAll());
        }
        else
        {
            if (size<0) return false;
            *this={};
            consume(QByteArray{});
        }
        return true;
    }
    bool changed(const QFile& file)
    {
        struct stat s{};
        if (::fstat(file.handle(),&s)) return true;
        if (device==s.st_dev && inode==s.st_ino && size==s.st_size &&
            modified.tv_sec==s.st_mtim.tv_sec && modified.tv_nsec==s.st_mtim.tv_nsec) return false;
        *this={s.st_dev,s.st_ino,s.st_size,s.st_mtim};
        return true;
    }
};
}
