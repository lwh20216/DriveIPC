#pragma once

#include "drive/core.hpp"

namespace drive
{
struct GrayImage
{
    unsigned width = 0, height = 0;
    std::vector<unsigned char> pixels;
};
GrayImage decodeCamera(const Header& h);
} // namespace drive
