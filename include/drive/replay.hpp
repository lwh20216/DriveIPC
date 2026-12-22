#pragma once

#include "drive/core.hpp"
#include <algorithm>
#include <stdexcept>

namespace drive
{
// Publishers and fusion must agree on seek boundaries, exclusive duration
// and the gap between loops. All values here are in source microseconds.
struct ReplayRange
{
    ReplayRange(const std::vector<Event>& events, uint64_t offsetUs, uint64_t durationUs)
        : origin(events.front().stamp+offsetUs), end(events.back().stamp), duration(durationUs)
    {
        if (origin<events.front().stamp || origin>end || end-origin>86400000000ULL)
            throw std::runtime_error("invalid source replay range");
        if (duration) end=origin+std::min(end-origin,duration);
    }

    bool contains(uint64_t stamp) const { return stamp>=origin && (!duration || stamp-origin<duration); }
    uint64_t period() const { return end-origin+750000; }
    uint64_t origin, end, duration;
};
} // namespace drive
