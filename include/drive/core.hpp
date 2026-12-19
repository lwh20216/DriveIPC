#pragma once

#include "iceoryx_posh/popo/untyped_publisher.hpp"
#include "iceoryx_posh/popo/untyped_subscriber.hpp"
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace drive
{
enum class Kind : uint32_t { Camera, Lidar, Radar, State, Vision, Cloud, RadarResult, Pose, Decision, Stress, Tracks };
Kind kind(const std::string& name);
const char* name(Kind kind);

struct Header
{
    uint32_t magic;
    Kind stream;
    uint64_t sequence;
    uint64_t utcUs;
    uint64_t sentNs;
    uint32_t bytes;
    uint32_t reserved;
};
constexpr uint32_t MAGIC = 0x44524956;
constexpr uint32_t MAX_BYTES = 14 * 1024 * 1024;
constexpr uint32_t END_OF_STREAM = 0x454f5301;
inline bool isEnd(const Header& header) { return header.bytes == 0 && header.reserved == END_OF_STREAM; }
struct Vehicle
{
    double x, y, z, speed, yaw;
};
struct Result
{
    uint64_t count;
    double a, b, c;
};
struct Event
{
    uint64_t stamp;
    Kind stream;
    std::string path;
    uint32_t size;
    uint64_t sequence = 0;
    uint64_t offset = 0;
    uint32_t format = 0;
};
class Dataset
{
  public:
    virtual ~Dataset() = default;
    virtual const std::vector<Event>& events() const = 0;
    virtual void read(const Event& event, void* destination) const = 0;
    virtual const std::string& calibration() const = 0;
};
std::unique_ptr<Dataset> openManifest(const std::string& path);
std::unique_ptr<Dataset> openCapture(const std::string& path);
std::unique_ptr<Dataset> openSource(const std::string& manifest, const std::string& capture);
std::string readCalibration(const std::string& path);

class CaptureWriter
{
  public:
    CaptureWriter(const std::string& path, const std::string& calibration);
    void append(const Header& header);
    void finish();
  private:
    std::string path_;
    std::ofstream output_;
};

class Options
{
  public:
    Options(int argc, char** argv);
    std::string get(const std::string& key, const std::string& fallback = {}) const;
    uint64_t number(const std::string& key, uint64_t fallback, uint64_t min, uint64_t max) const;
    double real(const std::string& key, double fallback, double min, double max) const;
  private:
    std::map<std::string, std::string> items_;
};

uint64_t ns();
bool running();
void waitUntil(uint64_t deadline);
void init(const std::string& node);
iox::capro::ServiceDescription topic(const std::string& session, Kind stream);

class Loan
{
  public:
    Loan(iox::popo::UntypedPublisher& publisher, uint32_t bytes, uint64_t timeoutNs=0);
    uint64_t waitNs() const { return waitNs_; }
    ~Loan();
    Loan(const Loan&) = delete;
    Loan& operator=(const Loan&) = delete;
    Header* data() const;
    void publish();
  private:
    iox::popo::UntypedPublisher& publisher_;
    Header* data_ = nullptr;
    uint64_t waitNs_ = 0;
};

class Received
{
  public:
    Received(iox::popo::UntypedSubscriber& subscriber, const void* data);
    ~Received();
    Received(const Received&) = delete;
    Received& operator=(const Received&) = delete;
    const Header& header() const;
    const void* raw() const { return data_; }
  private:
    iox::popo::UntypedSubscriber& subscriber_;
    const void* data_;
};
unsigned char* bytes(Header& head);
const unsigned char* bytes(const Header& head);
uint32_t fingerprint(const void* data, uint32_t length);

struct ChunkStamp
{
    explicit ChunkStamp(const void* payload);
    uint64_t segment, offset;
};

class Trace
{
  public:
    Trace(const std::string& file, std::string node);
    void event(const char* event, Kind stream, uint64_t seq, uint32_t bytes, uint64_t value = 0,
               const void* payload = nullptr, double extra = 0, uint64_t utcUs = 0);
    void message(const char* event, const Header& header, ChunkStamp stamp, uint32_t crc,
                 uint64_t at, uint64_t value);
  private:
    std::ofstream out_;
    std::string node_;
};
} // namespace drive
