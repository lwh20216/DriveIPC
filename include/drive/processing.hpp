#pragma once

#include "drive/core.hpp"

namespace drive
{
struct Processed
{
    Result summary{};
    std::vector<unsigned char> detail;
    uint32_t format = 0;
};

Processed visionResult(const Header& header);
Processed cloudResult(const Header& header);
Processed radarResult(const Header& header);
} // namespace drive
