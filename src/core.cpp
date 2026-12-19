#include "drive/core.hpp"

#include "iceoryx_hoofs/internal/relocatable_pointer/base_relative_pointer.hpp"
#include "iceoryx_hoofs/posix_wrapper/signal_watcher.hpp"
#include "iceoryx_posh/mepoo/chunk_header.hpp"
#include "iceoryx_posh/runtime/posh_runtime.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <new>
#include <sstream>
#include <stdexcept>
#include <sys/stat.h>
#include <thread>
#include <utility>
#include <unistd.h>
#include <zlib.h>

namespace drive
{
namespace
{
constexpr const char* names[] = {"camera","lidar","radar","state","vision","cloud","radar_summary","pose","decision","stress","tracks"};

class Manifest final : public Dataset
{
  public:
    explicit Manifest(const std::string& file)
    {
        std::ifstream input(file);
        if (!input)
            throw std::runtime_error("cannot open manifest: " + file);
        auto root = file.substr(0, file.find_last_of('/') + 1);
        calibration_ = readCalibration(root + "calibration.txt");
        std::map<std::string,uint64_t> sizes;
        std::string row;
        while (std::getline(input, row))
        {
            std::istringstream line(row);
            uint64_t stamp = 0;
            std::string stream, path;
            if (!(line >> stamp >> stream >> path) || path.empty() || path.front() == '/'
                || path.find("..") != std::string::npos)
                throw std::runtime_error("invalid manifest row: " + row);
            auto type = kind(stream);
            if (type > Kind::State)
                throw std::runtime_error("manifest may only contain raw sensors");
            path = root + path;
            auto size=sizes.find(path);
            if (size==sizes.end())
            {
                struct stat info {};
                if (::stat(path.c_str(), &info)!=0 || !S_ISREG(info.st_mode) || info.st_size<1)
                    throw std::runtime_error("invalid sensor file: "+path);
                size=sizes.emplace(path,static_cast<uint64_t>(info.st_size)).first;
            }
            uint64_t offset=0, length=size->second;
            line >> std::ws;
            if (!line.eof())
            {
                std::string extra;
                if (!(line >> offset >> length) || (line >> extra))
                    throw std::runtime_error("invalid manifest byte range: "+row);
            }
            if (!length || length>MAX_BYTES || offset>size->second || length>size->second-offset)
                throw std::runtime_error("invalid sensor payload range: "+path);
            events_.push_back({stamp,type,path,static_cast<uint32_t>(length),0,offset});
        }
        if (events_.empty())
            throw std::runtime_error("empty manifest");
        std::stable_sort(events_.begin(), events_.end(), [](const Event& a, const Event& b) { return a.stamp < b.stamp; });
    }
    const std::vector<Event>& events() const override { return events_; }
    const std::string& calibration() const override { return calibration_; }
    void read(const Event& event, void* target) const override
    {
        std::ifstream input(event.path, std::ios::binary);
        if (event.offset) input.seekg(static_cast<std::streamoff>(event.offset));
        if (!input.read(static_cast<char*>(target), event.size))
            throw std::runtime_error("cannot read " + event.path);
    }
  private:
    std::vector<Event> events_;
    std::string calibration_;
};
}

Kind kind(const std::string& value)
{
    for (uint32_t i = 0; i < sizeof(names) / sizeof(*names); ++i)
        if (value == names[i]) return static_cast<Kind>(i);
    throw std::runtime_error("unknown stream " + value);
}
const char* name(Kind value)
{
    const auto i = static_cast<uint32_t>(value);
    return i < sizeof(names) / sizeof(*names) ? names[i] : "unknown";
}
std::unique_ptr<Dataset> openManifest(const std::string& path)
{
    return std::make_unique<Manifest>(path);
}
Options::Options(int argc, char** argv)
{
    for (int i = 2; i < argc; i += 2)
    {
        const std::string key(argv[i]);
        if (key.size() < 3 || key.substr(0,2) != "--" || i + 1 >= argc
            || !items_.emplace(key.substr(2), argv[i+1]).second)
            throw std::runtime_error("expected unique --option value pairs");
    }
}
std::string Options::get(const std::string& key, const std::string& fallback) const
{
    auto i = items_.find(key);
    return i == items_.end() ? fallback : i->second;
}
uint64_t Options::number(const std::string& key, uint64_t fallback, uint64_t min, uint64_t max) const
{
    const auto s = get(key, std::to_string(fallback));
    size_t read = 0;
    const auto x = std::stoull(s, &read);
    if (read != s.size() || x < min || x > max)
        throw std::runtime_error("out of range: " + key);
    return x;
}
double Options::real(const std::string& key, double fallback, double min, double max) const
{
    const auto s = get(key, std::to_string(fallback));
    size_t read = 0;
    const auto x = std::stod(s, &read);
    if (read != s.size() || !std::isfinite(x) || x < min || x > max)
        throw std::runtime_error("out of range: " + key);
    return x;
}
uint64_t ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
bool running() { return !iox::posix::hasTerminationRequested(); }
void waitUntil(uint64_t deadline)
{
    while (running() && ns() < deadline)
        std::this_thread::sleep_for(std::chrono::nanoseconds(std::min<uint64_t>(deadline - std::min(deadline, ns()), 5000000)));
}
void init(const std::string& node)
{
    const auto full = "drv-" + node + "-" + std::to_string(getpid());
    iox::runtime::PoshRuntime::initRuntime(iox::RuntimeName_t{iox::cxx::TruncateToCapacity, full.c_str()});
    static_cast<void>(running());
}
iox::capro::ServiceDescription topic(const std::string& session, Kind stream)
{
    if (session.empty() || session.size() > 40)
        throw std::runtime_error("invalid session id");
    return {"DriveIPC", iox::capro::IdString_t{iox::cxx::TruncateToCapacity, session.c_str()},
            iox::capro::IdString_t{iox::cxx::TruncateToCapacity, name(stream)}};
}
Loan::Loan(iox::popo::UntypedPublisher& p, uint32_t length, uint64_t timeoutNs) : publisher_(p)
{
    if (length > MAX_BYTES) throw std::runtime_error("maximum payload exceeded");
    uint64_t start=0;
    while (true)
    {
        auto result = p.loan(sizeof(Header) + length, alignof(Header));
        if (!result.has_error())
        {
            data_ = new(result.value()) Header{MAGIC, Kind::Stress, 0, 0, 0, length, 0};
            break;
        }
        if (!timeoutNs || result.get_error()!=iox::popo::AllocationError::RUNNING_OUT_OF_CHUNKS) break;
        if (!start) start=ns();
        const auto now=ns();
        if (!running() || now-start>=timeoutNs) break;
        waitUntil(now+std::min<uint64_t>(5000000,timeoutNs-(now-start)));
        if (!running()) break;
    }
    if (start) waitNs_=ns()-start;
}
Loan::~Loan() { if (data_) publisher_.release(data_); }
Header* Loan::data() const { return data_; }
void Loan::publish()
{
    if (!data_) throw std::logic_error("publish requires an outstanding loan");
    publisher_.publish(std::exchange(data_, nullptr));
}

Received::Received(iox::popo::UntypedSubscriber& s, const void* data) : subscriber_(s), data_(data) {}
Received::~Received() { subscriber_.release(data_); }
const Header& Received::header() const
{
    const auto size = iox::mepoo::ChunkHeader::fromUserPayload(data_)->userPayloadSize();
    if (size < sizeof(Header))
        throw std::runtime_error("short IPC header");
    const auto& h = *static_cast<const Header*>(data_);
    if (h.magic != MAGIC || h.bytes != size - sizeof(Header) || h.stream > Kind::Tracks
        || (h.bytes == 0 && !isEnd(h)))
        throw std::runtime_error("invalid IPC payload");
    return h;
}
unsigned char* bytes(Header& h) { return reinterpret_cast<unsigned char*>(&h + 1); }
const unsigned char* bytes(const Header& h) { return reinterpret_cast<const unsigned char*>(&h + 1); }
uint32_t fingerprint(const void* data, uint32_t length)
{
    return crc32(0, static_cast<const Bytef*>(data), length);
}
ChunkStamp::ChunkStamp(const void* payload) : segment(0), offset(0)
{
    if (!payload) return;
    const iox::rp::BaseRelativePointer pointer(const_cast<void*>(payload));
    segment=pointer.getId();
    offset=pointer.getOffset();
}

Trace::Trace(const std::string& file, std::string node) : node_(std::move(node))
{
    if (file.empty()) return;
    out_.open(file, std::ios::out);
    if (!out_) throw std::runtime_error("cannot open trace " + file);
    out_ << "event\tns\tpid\tnode\tstream\tseq\tbytes\tvalue\tsegment\toffset\textra\tutc_us\tcrc32\n";
}
void Trace::event(const char* e, Kind stream, uint64_t seq, uint32_t size, uint64_t value, const void* payload,
                  double extra, uint64_t utcUs)
{
    if (!out_.is_open()) return;
    const ChunkStamp stamp(payload);
    out_ << e << '\t' << ns() << '\t' << getpid() << '\t' << node_ << '\t' << name(stream) << '\t' << seq
         << '\t' << size << '\t' << value << '\t' << stamp.segment << '\t' << stamp.offset << '\t' << extra
         << '\t' << utcUs << "\t\n";
    out_.flush();
}

void Trace::message(const char* e,const Header& header,ChunkStamp stamp,uint32_t crc,uint64_t at,uint64_t value)
{
    if (!out_.is_open()) return;
    out_ << e << '\t' << at << '\t' << getpid() << '\t' << node_ << '\t' << name(header.stream)
         << '\t' << header.sequence << '\t' << header.bytes << '\t' << value
         << '\t' << stamp.segment << '\t' << stamp.offset << "\t0\t" << header.utcUs << '\t' << crc << '\n';
    out_.flush();
}
} // namespace drive
