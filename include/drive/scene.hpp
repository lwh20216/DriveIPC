#pragma once

#include "drive/core.hpp"
#include <deque>
#include <stdexcept>

namespace drive
{
constexpr uint32_t RADAR_POWER_MAGIC = 0x31505244; // DRP1, derived polar intensity points
constexpr int GRID_FORWARD = 80;
constexpr int GRID_LATERAL = 60;
constexpr int GRID_BACK = 12;
constexpr int GRID_HALF_WIDTH = GRID_LATERAL/2;
constexpr int FRONT_START_M = 6;
constexpr int FRONT_LIMIT_M = 60;
constexpr float FRONT_HALF_WIDTH_M = 1.8f;
constexpr uint32_t MAX_PREVIEW_POINTS = 4096;
constexpr double NAVTECH_BIN_M = .04381;
constexpr double NAVTECH_OFFSET_M = -.31;
struct Motion
{
    Vehicle pose;
    double distance; // accumulated horizontal distance in this continuous segment
    double yawRate;
    uint64_t deltaUs; // zero at a discontinuity
};
struct SpatialPoint
{
    float x, y, z, value;
};

class SceneSink
{
  public:
    explicit SceneSink(std::string path);
    void accept(const Header& header);
    void refresh();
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
    // Keep bounded samples so the viewer can use the exact stamps selected by fusion.
    std::map<Kind, std::map<uint64_t, Entry>> history_;
    struct Position { uint64_t stamp; double x,y; };
    std::deque<Position> pathHistory_;
    uint64_t lastSnapshot_ = 0;
    bool dirty_ = false;
};
} // namespace drive
