#pragma once

#include "drive/core.hpp"

namespace drive
{
struct Image
{
    unsigned width = 0, height = 0;
    std::vector<unsigned char> pixels;
};
Image decodeCamera(const Header& h, bool rgb = false);
} // namespace drive
