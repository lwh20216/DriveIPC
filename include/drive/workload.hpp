#pragma once

#include "drive/core.hpp"

namespace drive
{
struct RecordedFrame
{
    uint64_t utc;
    uint32_t checksum;
    std::vector<unsigned char> payload;
};

struct RecordedWorkload
{
    std::vector<RecordedFrame> frames;
    uint64_t period = 0;
    uint32_t maxBytes = 0;
};

RecordedWorkload recordedWorkload(const std::string& manifest, const std::string& capture, Kind stream);
} // namespace drive
