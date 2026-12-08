#pragma once

#include "drive/core.hpp"
#include <cstring>
#include <stdexcept>

namespace drive
{
// TruckScenes radar adapter: eight float32 fields per return, in ego coordinates.
constexpr uint32_t RADAR_CLOUD_MAGIC = 0x31524344; // DCR1, little endian
struct RadarPoint
{
    float x, y, z, vx, vy, vz, rcs, radial;
};
struct SpatialPoint
{
    float x, y, z, value;
};
struct PreviewSize
{
    uint32_t width, height;
};

inline bool isRadarCloud(const void* payload, size_t size)
{
    uint32_t magic = 0;
    if (size < 8)
        return false;
    std::memcpy(&magic, payload, sizeof(magic));
    return magic == RADAR_CLOUD_MAGIC;
}

inline size_t radarCount(const void* payload, size_t size)
{
    uint32_t count = 0;
    if (!isRadarCloud(payload, size))
        return 0;
    std::memcpy(&count, static_cast<const unsigned char*>(payload) + 4, sizeof(count));
    if ((size - 8) % sizeof(RadarPoint) || count != (size - 8) / sizeof(RadarPoint))
        throw std::runtime_error("invalid RadarCloud record size");
    return count;
}

class SceneSink
{
  public:
    explicit SceneSink(std::string path);
    void accept(const Header& header);
    void flush();
  private:
    struct Entry
    {
        uint64_t sequence;
        uint64_t utc;
        uint32_t format;
        std::vector<unsigned char> body;
    };
    std::string path_;
    std::map<Kind, Entry> frames_;
    uint64_t lastSnapshot_ = 0;
};
} // namespace drive
