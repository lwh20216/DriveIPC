#include "telemetry_table.hpp"
#include "file_stamp.hpp"
#include "console_views.hpp"

#include <QAbstractTableModel>
#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QFile>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSortFilterProxyModel>
#include <QSpinBox>
#include <QTableView>
#include <QUrl>
#include <algorithm>

namespace console
{
namespace
{
constexpr int PAGE_ROWS = 256;

struct Column
{
    QString title;
    QString field;
    int width = 116;
    bool number = false;
    bool hex = false;
};

struct Record
{
    QStringList fields;
    QString raw;
};

Column column(const QString& field)
{
    static const QHash<QString,Column> known{
        {"pid",{"PID","",78,true}}, {"runtime",{"进程名","",185}}, {"state",{"状态","",64}},
        {"threads",{"线程数","",82,true}}, {"cpu_one_core_pct",{"CPU · 单核 (%)","",136,true}},
        {"rss_kib",{"RSS (KiB)","",112,true}}, {"pss_kib",{"PSS (KiB)","",112,true}},
        {"snapshot_ns",{"采样单调时钟 (ns)","",171,true}}, {"ns",{"事件单调时钟 (ns)","",171,true}},
        {"utc_us",{"采集 UTC (µs)","",168,true}}, {"group_index",{"池组","",76,true}},
        {"chunk_bytes",{"块大小 (B)","",112,true}}, {"used",{"已用块","",78,true}},
        {"total",{"总块数","",78,true}}, {"min_free",{"最低空闲块","",106,true}},
        {"direction",{"方向","",74}}, {"index_or_id",{"端口 ID / 索引","",132,true}},
        {"instance",{"服务实例","",175}}, {"stream",{"主题","",126}}, {"event",{"事件","",150}},
        {"subscriber_index",{"订阅者索引","",113,true}}, {"fifo_size",{"队列长度","",99,true}},
        {"fifo_capacity",{"队列容量","",99,true}}, {"capro_state",{"CaPro 状态码","",115,true}},
        {"discovered_service",{"服务","",132}}, {"port_id",{"端口 ID","",112,true}},
        {"payload_bytes",{"载荷 (B)","",112,true}}, {"chunks_per_minute",{"块 / 分钟","",112,true}},
        {"last_interval_ns",{"最近发送间隔 (ns)","",170,true}}, {"node",{"节点","",142}},
        {"seq",{"序号","",105,true}}, {"bytes",{"载荷 (B)","",112,true}},
        {"value",{"原始值","",143,true}}, {"segment",{"共享段 ID","",112,true}},
        {"offset",{"相对偏移 (B)","",125,true}}, {"extra",{"附加值","",133,true}},
        {"metric",{"指标名","",225}}, {"unit",{"单位","",82}},
        {"map_start",{"起始地址 (hex)","",153,true,true}}, {"map_end",{"结束地址 (hex)","",153,true,true}},
        {"map_perm",{"权限","",78}}, {"map_offset",{"文件偏移 (hex)","",135,true,true}},
        {"map_dev",{"设备号","",82}}, {"map_inode",{"inode","",96,true}}, {"map_path",{"路径","",290}},
        {"proc_maps_row",{"映射原始行","",300}}
    };
    auto result = known.value(field,{field,{},130,false});
    result.field = field;
    return result;
}

class TableModel final : public QAbstractTableModel
{
  public:
    using QAbstractTableModel::QAbstractTableModel;
    int rowCount(const QModelIndex& parent = {}) const override { return parent.isValid() ? 0 : int(records_.size()); }
    int columnCount(const QModelIndex& parent = {}) const override { return parent.isValid() ? 0 : int(columns_.size()); }
    QVariant headerData(int section,Qt::Orientation direction,int role) const override
    {
        if (direction!=Qt::Horizontal || section<0 || section>=columns_.size()) return {};
        const auto& meta = columns_[section];
        if (role==Qt::DisplayRole) return meta.title;
        if (role==Qt::ToolTipRole) return meta.field;
        if (role==Qt::TextAlignmentRole && meta.number) return int(Qt::AlignRight|Qt::AlignVCenter);
        return {};
    }
    QVariant data(const QModelIndex& index,int role) const override
    {
        if (!index.isValid()) return {};
        const auto& meta=columns_[index.column()];
        const auto value=records_[index.row()].fields.value(index.column());
        if (role==Qt::DisplayRole || role==Qt::ToolTipRole || role==Qt::UserRole) return value;
        if (role==Qt::TextAlignmentRole && meta.number) return int(Qt::AlignRight|Qt::AlignVCenter);
        return {};
    }
    void replace(const QStringList& headers,QList<Record> records,bool structure=true)
    {
        if (!structure)
        {
            // A growing trace page must not reset the proxy or its selection.
            const int next=records.size();
            if (next>rowCount())
            {
                beginInsertRows({},rowCount(),next-1);
                records_+=records.mid(rowCount());
                endInsertRows();
            }
            else if (next<rowCount())
            {
                beginRemoveRows({},next,rowCount()-1);
                records_.resize(next);
                endRemoveRows();
            }
            int first=0,last=next-1;
            while (first<=last && records[first].raw==records_[first].raw) ++first;
            while (last>=first && records[last].raw==records_[last].raw) --last;
            if (first>last) return;
            records_=std::move(records);
            emit dataChanged(index(first,0),index(last,columnCount()-1));
            return;
        }
        beginResetModel();
        columns_.clear();
        for (const auto& name:headers) columns_.append(column(name));
        records_=std::move(records);
        endResetModel();
    }
    const Column& meta(int column) const { return columns_[column]; }
    const Record& record(int row) const { return records_[row]; }
  private:
    QList<Column> columns_;
    QList<Record> records_;
};

class NumericSort final : public QSortFilterProxyModel
{
  public:
    NumericSort(TableModel* model,QObject* parent) : QSortFilterProxyModel(parent),model_(model) { setSourceModel(model); }
  protected:
    bool lessThan(const QModelIndex& left,const QModelIndex& right) const override
    {
        const auto& meta=model_->meta(left.column());
        const auto a=left.data(Qt::UserRole).toString(), b=right.data(Qt::UserRole).toString();
        if (meta.number)
        {
            bool aOk=false,bOk=false;
            const auto n=a.toULongLong(&aOk,meta.hex ? 16 : 10), m=b.toULongLong(&bOk,meta.hex ? 16 : 10);
            if (aOk && bOk) return n<m;
            const auto x=a.toDouble(&aOk), y=b.toDouble(&bOk);
            if (aOk && bOk) return x<y;
            if (aOk!=bOk) return aOk;
        }
        return QString::localeAwareCompare(a,b)<0;
    }
  private:
    TableModel* model_;
};

QString noNewline(QByteArray line)
{
    if (line.endsWith('\n')) line.chop(1);
    if (line.endsWith('\r')) line.chop(1);
    return QString::fromUtf8(line);
}

Record parseRow(const QString& line,bool maps,bool system)
{
    if (maps)
    {
        const auto tab=line.indexOf('\t');
        const auto raw=line.mid(tab+1);
        static const QRegularExpression pattern(R"(^([0-9a-fA-F]+)-([0-9a-fA-F]+)\s+(\S+)\s+([0-9a-fA-F]+)\s+(\S+)\s+(\d+)(?:[ \t]+(.*))?$)");
        const auto match=pattern.match(raw);
        if (tab>0 && match.hasMatch()) return {{line.left(tab),match.captured(1),match.captured(2),match.captured(3),
                                               match.captured(4),match.captured(5),match.captured(6),match.captured(7),raw},line};
        return {{line.left(tab),{},{},{},{},{},{},{},raw},line};
    }
    auto fields=line.split('\t');
    if (system)
    {
        const auto key=fields.value(0);
        fields.append(key.endsWith("_kiB") ? "KiB" : key.endsWith("_bytes") ? "B" : "次");
    }
    return {std::move(fields),line};
}
} // namespace

class RawTelemetry::View
{
  public:
    View(RawTelemetry* owner,const QList<QPair<QString,QString>>& sources) : owner_(owner)
    {
        auto* layout=new QVBoxLayout(owner);
        layout->setContentsMargins(6,6,6,6);
        auto* tools=add(layout,new QHBoxLayout);
        source_=add(tools,new QComboBox);
        source_->setObjectName("rawSource");
        for (const auto& value:sources) source_->addItem(value.first,value.second);
        process_=add(tools,new QComboBox(owner));
        process_->setMinimumContentsLength(12);
        process_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        status_=add(tools,new QLabel(owner));
        status_->setProperty("muted",true);
        auto* actions=add(layout,new QHBoxLayout);
        tools->addStretch();
        page_=add(actions,new QSpinBox(owner));
        page_->setRange(1,1);
        page_->setPrefix("页 ");
        page_->setToolTip("每页 256 行。表头对当前页排序。");
        follow_=add(actions,new QPushButton("跟随最新",owner));
        follow_->setCheckable(true);
        follow_->setChecked(true);
        actions->addStretch();
        auto* detail=add(actions,new QPushButton("完整行"));
        auto* open=add(actions,new QPushButton("源文件"));
        detail->setToolTip("查看选中记录的全部字段和完整原始行");
        open->setToolTip("打开完整原始监控文件");

        model_=new TableModel(owner);
        proxy_=new NumericSort(model_,owner);
        table_=add(layout,new QTableView,1);
        table_->setObjectName("rawTelemetryTable");
        table_->setMinimumSize(110,46);
        table_->setModel(proxy_);
        table_->setSortingEnabled(true);
        configureTable(table_);
        table_->setSelectionMode(QAbstractItemView::SingleSelection);
        table_->horizontalHeader()->setSectionsMovable(true);

        for (auto* selector:{source_,process_})
            QObject::connect(selector,&QComboBox::currentIndexChanged,owner,[this] { refresh(folder_,active_); });
        QObject::connect(page_,&QSpinBox::valueChanged,owner,[this] {
            follow_->setChecked(false);
            showPage(true);
        });
        QObject::connect(follow_,&QPushButton::clicked,owner,[this] { showPage(true); });
        QObject::connect(table_,&QTableView::doubleClicked,owner,[this](const QModelIndex&) { details(); });
        QObject::connect(detail,&QPushButton::clicked,owner,[this] { details(); });
        QObject::connect(open,&QPushButton::clicked,owner,[this] {
            if (QFileInfo(path_).isFile()) QDesktopServices::openUrl(QUrl::fromLocalFile(path_));
        });
    }

    void refresh(const QString& folder,bool active)
    {
        folder_=folder;
        active_=active;
        const auto source=source_->currentData().toString();
        const bool traces=source=="@traces";
        process_->setVisible(traces);
        if (traces)
        {
            const auto old=process_->currentText();
            const auto files=folder.isEmpty() ? QStringList{} : QDir(folder).entryList({"trace-*.tsv"},QDir::Files);
            if (files!=processFiles_)
            {
                const QSignalBlocker block(process_);
                process_->clear();
                process_->addItems(files);
                if (files.contains(old)) process_->setCurrentText(old);
                else if (files.contains("trace-pub-lidar.tsv")) process_->setCurrentText("trace-pub-lidar.tsv");
                processFiles_=files;
            }
        }
        const auto name=traces ? process_->currentText() : source;
        const auto observed=folder.isEmpty() || name.isEmpty() ? QString{} : fileIn(folder,name);
        const auto final=traces || folder.isEmpty() ? QString{} : fileIn(folder,"active-"+name);
        const auto path=!active && !final.isEmpty() && QFileInfo::exists(final) ? final : observed;
        if (path!=path_)
        {
            path_=path;
            resetIndex();
            snapshot_.clear();
            stamp_={};
            append_=traces || name=="pool-history.tsv";
            maps_=name=="maps.tsv";
            system_=name=="system.tsv";
            follow_->setChecked(true);
        }

        QFile file(path_);
        if (path_.isEmpty() || !file.open(QIODevice::ReadOnly))
        {
            status_->setText("暂无采样");
            resetIndex();
            shownHeaders_.clear();
            stamp_={};
            if (model_->rowCount()) model_->replace({},{});
            return;
        }
        const auto previous=stamp_;
        if (!stamp_.changed(file) && lastPage_>=0) return;
        if (append_)
        {
            if (file.size()<=previous.size || previous.inode!=stamp_.inode || previous.device!=stamp_.device)
                resetIndex();
            file.seek(scanPosition_);
            index(file);
            showPage(false);
        }
        else
        {
            const auto input=file.readAll();
            if (input==snapshot_ && lastPage_>=0) return;
            snapshot_=input;
            resetIndex();
            QBuffer buffer(&snapshot_);
            buffer.open(QIODevice::ReadOnly);
            index(buffer);
            showPage(true);
        }
    }

  private:
    void resetIndex()
    {
        offsets_.clear();
        header_.clear();
        scanPosition_=0;
        lastPage_=-1;
    }

    void index(QIODevice& file)
    {
        if (!scanPosition_)
        {
            const auto first=file.readLine();
            if (!first.endsWith('\n')) return;
            header_=noNewline(first).split('\t');
            rawHeader_=first;
            scanPosition_=file.pos();
        }
        while (!file.atEnd())
        {
            const auto position=file.pos();
            const auto line=file.readLine();
            if (!line.endsWith('\n')) break;
            scanPosition_=file.pos();
            // Archives created in older versions repeat the same header in the pool history.
            if (line!=rawHeader_ && line!="\n" && line!="\r\n") offsets_.push_back(position);
        }
    }

    void showPage(bool force)
    {
        const auto count=offsets_.size();
        const int pages=std::max(1,int((count+PAGE_ROWS-1)/PAGE_ROWS));
        const QSignalBlocker block(page_);
        page_->setRange(1,pages);
        if (follow_->isChecked()) page_->setValue(pages);
        page_->setEnabled(pages>1);
        const int selected=page_->value();
        const auto first=qsizetype(selected-1)*PAGE_ROWS;
        const auto last=std::min(count,first+PAGE_ROWS);
        status_->setText(QString("%1 行  ·  %2/%3 页").arg(count).arg(selected).arg(pages));
        const auto shownRows=last-first;
        if (!force && selected==lastPage_ && shownRows==lastPageRows_) return;
        lastPage_=selected;
        lastPageRows_=shownRows;
        auto headings=header_;
        if (maps_) headings={"pid","map_start","map_end","map_perm","map_offset","map_dev","map_inode","map_path","proc_maps_row"};
        if (system_) headings.append("unit");
        QList<Record> records;
        QFile file(path_);
        QBuffer snap(&snapshot_);
        QIODevice& input=append_ ? static_cast<QIODevice&>(file) : static_cast<QIODevice&>(snap);
        if (input.open(QIODevice::ReadOnly))
        {
            for (auto i=first;i<last;++i)
            {
                input.seek(offsets_[i]);
                auto row=parseRow(noNewline(input.readLine()),maps_,system_);
                while (headings.size()<row.fields.size()) headings.append(QString("字段 %1").arg(headings.size()+1));
                records.append(std::move(row));
            }
        }
        const auto scroll=table_->verticalScrollBar()->value();
        const auto hscroll=table_->horizontalScrollBar()->value();
        const bool structure=headings!=shownHeaders_;
        const auto previous=proxy_->mapToSource(table_->currentIndex());
        const auto key=[this](const Record& record) {
            if (append_) return record.raw;
            if (maps_ || source_->currentData().toString()=="ports.tsv") return record.fields.value(0)+'|'+record.fields.value(1);
            return record.fields.value(0);
        };
        const auto focused=!structure && previous.isValid() ? key(model_->record(previous.row())) : QString{};
        model_->replace(headings,std::move(records),structure);
        if (structure)
        {
            for (int i=0;i<model_->columnCount();++i) table_->setColumnWidth(i,model_->meta(i).width);
            const auto time=std::max(headings.indexOf("ns"),headings.indexOf("snapshot_ns"));
            table_->sortByColumn(std::max<qsizetype>(0,time),Qt::AscendingOrder);
            shownHeaders_=headings;
        }
        for (int col=0;col<model_->columnCount();++col)
        {
            // ASCII is monospaced. Paths with fallback glyphs need exact metrics.
            const auto metrics=table_->fontMetrics();
            int pixels=0;
            qsizetype length=0;
            for (int row=0;row<model_->rowCount();++row)
            {
                const auto field=model_->record(row).fields.value(col);
                if (std::all_of(field.cbegin(),field.cend(),[](QChar c){ return c.unicode()<128; })) length=std::max(length,field.size());
                else pixels=std::max(pixels,metrics.horizontalAdvance(field));
            }
            const int width=std::max(pixels,qCeil(length*QFontMetricsF(metrics).horizontalAdvance('0')))+18;
            if (width>table_->columnWidth(col)) table_->setColumnWidth(col,width);
        }
        if (!focused.isEmpty())
            for (int row=0;row<model_->rowCount();++row)
                if (key(model_->record(row))==focused)
                {
                    table_->setCurrentIndex(proxy_->mapFromSource(model_->index(row,previous.column())));
                    break;
                }
        table_->verticalScrollBar()->setValue(scroll);
        table_->horizontalScrollBar()->setValue(hscroll);
    }

    void details()
    {
        const auto index=proxy_->mapToSource(table_->currentIndex());
        if (!index.isValid()) return;
        const auto record=model_->record(index.row());
        auto* dialog=new QDialog(owner_);
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        dialog->setWindowTitle("原始采样 · "+QFileInfo(path_).fileName());
        dialog->resize(710,430);
        auto* layout=new QVBoxLayout(dialog);
        auto* text=new QPlainTextEdit(dialog);
        text->setReadOnly(true);
        QStringList fields;
        for (int col=0;col<model_->columnCount();++col)
            fields.append(model_->meta(col).field+"  "+record.fields.value(col));
        text->setPlainText(fields.join('\n')+"\n\n原始记录\n"+record.raw);
        layout->addWidget(text,1);
        auto* copy=new QPushButton("复制原始行",dialog);
        layout->addWidget(copy,0,Qt::AlignRight);
        QObject::connect(copy,&QPushButton::clicked,dialog,[line=record.raw] { QApplication::clipboard()->setText(line); });
        dialog->show();
    }

    RawTelemetry* owner_;
    QComboBox *source_,*process_;
    QTableView* table_;
    QLabel* status_;
    QSpinBox* page_;
    QPushButton* follow_;
    TableModel* model_;
    NumericSort* proxy_;
    QString folder_,path_;
    QStringList processFiles_,shownHeaders_,header_;
    QByteArray snapshot_,rawHeader_;
    FileStamp stamp_;
    QList<qint64> offsets_;
    qint64 scanPosition_=0;
    qsizetype lastPageRows_=0;
    int lastPage_=-1;
    bool active_=false,append_=false,maps_=false,system_=false;
};

RawTelemetry::RawTelemetry(const QList<QPair<QString,QString>>& sources,QWidget* parent)
    : QWidget(parent),view_(std::make_unique<View>(this,sources)) {}
RawTelemetry::~RawTelemetry() = default;
void RawTelemetry::refresh(const QString& folder,bool active) { view_->refresh(folder,active); }
} // namespace console
