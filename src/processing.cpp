#include "drive/processing.hpp"
#include "drive/camera.hpp"
#include "drive/scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace drive
{
namespace
{
void append(std::vector<unsigned char>& output, const void* bytes, size_t size)
{
    if (size)
    {
        const auto* begin = static_cast<const unsigned char*>(bytes);
        output.insert(output.end(), begin, begin+size);
    }
}

template<class T>
T at(const Header& header, size_t offset)
{
    T value{};
    std::memcpy(&value, bytes(header)+offset, sizeof(T));
    return value;
}

bool inside(float x, float y, float z)
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z)
        && x >= -12 && x < 68 && std::abs(y) <= 30 && z >= -3 && z < 5;
}
} // namespace

Processed visionResult(const Header& h)
{
    const auto image = decodeCamera(h);
    uint64_t edge = 0, total = 0, samples = 0;
    for (unsigned y = 4; y < image.height; y += 4)
        for (unsigned x = 4; x < image.width; x += 4)
        {
            const auto p = image.pixels[y*image.width+x];
            total += p;
            ++samples;
            edge += std::abs(int(p)-image.pixels[y*image.width+x-4]) > 28;
        }
    Processed result;
    result.summary = {edge, samples ? double(total)/samples : 0, double(image.width), double(image.height)};
    // A viewable C++ luminance-gradient thumbnail from the consumed camera frame.
    const PreviewSize size{160, std::max(1U, 160*image.height/image.width)};
    const unsigned height = std::min(size.height, 120U);
    const PreviewSize preview{size.width,height};
    append(result.detail,&preview,sizeof(preview));
    for (unsigned y=0; y<height; ++y)
        for (unsigned x=0; x<preview.width; ++x)
        {
            const auto row = y*image.height/height;
            const auto column = x*image.width/preview.width;
            const auto point = image.pixels[row*image.width+column];
            const auto beside = image.pixels[row*image.width+(column ? column-1 : column)];
            const auto above = image.pixels[(row ? row-1 : row)*image.width+column];
            const auto gradient = std::abs(int(point)-beside)+std::abs(int(point)-above);
            result.detail.push_back(static_cast<unsigned char>(std::min(255,gradient*4)));
        }
    return result;
}

Processed cloudResult(const Header& h)
{
    using Point = std::array<float,3>;
    constexpr auto stride = 6*sizeof(float);
    if (h.bytes % stride)
        throw std::runtime_error("point layout requires six float32 fields per row");
    uint64_t inSector = 0;
    auto nearest = std::numeric_limits<double>::infinity();
    constexpr size_t width = 80;
    constexpr size_t height = 60;
    std::array<uint16_t,width*height> grid{};
    for (uint32_t i=0; i<h.bytes; i+=stride)
    {
        const auto point = at<Point>(h,i);
        const auto x=point[0], y=point[1], z=point[2];
        if (x > 1 && x < 60 && std::abs(y) < 1.8f && z > -1.25f && z < 1.9f)
        {
            ++inSector;
            nearest = std::min(nearest,double(x));
        }
        if (!inside(x,y,z) || y >= 30 || z < -0.40f || z >= 2.6f)
            continue;
        auto& hits = grid[static_cast<size_t>(x+12)*height+static_cast<size_t>(y+30)];
        if (hits < std::numeric_limits<uint16_t>::max()) ++hits;
    }
    Processed result;
    size_t occupied = 0;
    for (size_t x=0; x<width; ++x)
        for (size_t y=0; y<height; ++y)
        {
            const auto hits = grid[x*height+y];
            if (hits < 3)
                continue;
            ++occupied;
            const SpatialPoint item{static_cast<float>(x)-11.5f,static_cast<float>(y)-29.5f,0,float(hits)};
            append(result.detail,&item,sizeof(item));
        }
    result.summary = {inSector, std::isfinite(nearest) ? nearest : -1, double(h.bytes/stride), double(occupied)};
    return result;
}

Processed radarResult(const Header& h)
{
    Processed result;
    if (isRadarCloud(bytes(h),h.bytes))
    {
        result.format = RADAR_CLOUD_MAGIC;
        uint64_t kept = 0;
        double nearest = std::numeric_limits<double>::infinity();
        double strongest = -std::numeric_limits<double>::infinity();
        const auto n = radarCount(bytes(h),h.bytes);
        for (size_t i=0; i<n; ++i)
        {
            const auto point = at<RadarPoint>(h,8+i*sizeof(RadarPoint));
            if (!inside(point.x,point.y,point.z) || !std::isfinite(point.radial) || !std::isfinite(point.rcs))
                continue;
            ++kept;
            nearest = std::min(nearest,double(std::hypot(point.x,point.y)));
            strongest = std::max(strongest,double(point.rcs));
            if (kept <= 4800)
            {
                const SpatialPoint item{point.x,point.y,point.z,point.radial};
                append(result.detail,&item,sizeof(item));
            }
        }
        result.summary = {kept,std::isfinite(nearest) ? nearest : -1,std::isfinite(strongest) ? strongest : 0,double(n)};
        return result;
    }

    const auto image = decodeCamera(h);
    if (image.width < 100 || image.height < 2)
        throw std::runtime_error("invalid Navtech polar scan");
    uint64_t count = 0;
    int maximum = 0;
    unsigned maxBin = 0;
    for (unsigned row=0; row<image.height; ++row)
    {
        const auto* ray = image.pixels.data()+row*image.width;
        const auto angle = (unsigned(ray[8])+256U*unsigned(ray[9]))*3.141592653589793/2800;
        for (unsigned col=28; col<image.width; ++col)
        {
            const auto p = ray[col];
            if (p > 160) ++count;
            if (p > maximum) { maximum = p; maxBin = col-11; }
            if (row%2 || col%4 || p <= 180 || (col-11)*0.0596 > 66 || result.detail.size() >= 4800*sizeof(SpatialPoint))
                continue;
            const auto range = (col-11)*0.0596;
            const SpatialPoint item{float(range*std::cos(angle)),float(range*std::sin(angle)),0,float(p)/255};
            append(result.detail,&item,sizeof(item));
        }
    }
    result.summary = {count,maxBin*0.0596,double(maximum),double(image.height)};
    return result;
}
} // namespace drive
