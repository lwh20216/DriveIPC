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
enum class Kind : uint32_t { Camera, Lidar, Radar, State, Vision, Cloud, RadarResult, Pose, Decision, Stress };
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
};
class Dataset
{
  public:
    virtual ~Dataset() = default;
    virtual const std::vector<Event>& events() const = 0;
    virtual void read(const Event& event, void* destination) const = 0;
};
std::unique_ptr<Dataset> openManifest(const std::string& path);

class Options
{
  public:
    Options(int argc, char** argv);
    std::string get(const std::string& key, const std::string& fallback = {}) const;
    uint64_t number(const std::string& key, uint64_t fallback, uint64_t min, uint64_t max) const;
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
    Loan(iox::popo::UntypedPublisher& publisher, uint32_t bytes);
    ~Loan();
    Loan(const Loan&) = delete;
    Loan& operator=(const Loan&) = delete;
    Header* data() const;
    void publish();
  private:
    iox::popo::UntypedPublisher& publisher_;
    Header* data_ = nullptr;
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
const unsigned char* bytes(const Header& head);
uint32_t fingerprint(const void* data, uint32_t length);

class Trace
{
  public:
    Trace(const std::string& file, std::string node);
    void event(const char* event, Kind stream, uint64_t seq, uint32_t bytes, uint64_t value = 0,
               const void* payload = nullptr, double extra = 0);
  private:
    std::ofstream out_;
    std::string node_;
};
} // namespace drive
