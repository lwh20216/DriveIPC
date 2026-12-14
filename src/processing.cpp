#include "drive/processing.hpp"
#include "drive/camera.hpp"
#include "drive/scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <sstream>

namespace drive
{
namespace
{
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

namespace
{
constexpr float VOXEL = 0.5f;
constexpr int NX = GRID_FORWARD*2;
constexpr int NY = GRID_LATERAL*2;
constexpr int GROUND_BLOCK = 8; // 4 m tiles
constexpr int GROUND_NY = NY/GROUND_BLOCK;
constexpr int GROUND_NX = NX/GROUND_BLOCK;
constexpr int GROUND_BINS = 13;
constexpr float GROUND_MIN = -1.6f;
constexpr float GROUND_STEP = 0.2f;

struct Voxel
{
    uint32_t hits = 0;
    float lowX = 100, highX = -100, lowY = 100, highY = -100, lowZ = 6, highZ = -3;
    float xSum = 0, ySum = 0;
    void add(float x, float y, float z)
    {
        ++hits;
        lowX = std::min(lowX,x); highX = std::max(highX,x);
        lowY = std::min(lowY,y); highY = std::max(highY,y);
        lowZ = std::min(lowZ,z); highZ = std::max(highZ,z);
        xSum += x; ySum += y;
    }
};

Box3d fitBox(const std::vector<int>& group, const std::vector<Voxel>& grid)
{
    double x = 0, y = 0, xx = 0, xy = 0, yy = 0;
    uint32_t hits = 0;
    float loZ = 6, hiZ = -3;
    for (const auto index : group)
    {
        const auto& cell = grid[index];
        const double px = cell.xSum/cell.hits, py = cell.ySum/cell.hits;
        const double weight = std::min(16U,cell.hits);
        x += px*weight; y += py*weight;
        xx += px*px*weight; xy += px*py*weight; yy += py*py*weight;
        hits += weight;
        loZ = std::min(loZ,cell.lowZ); hiZ = std::max(hiZ,cell.highZ);
    }
    // Orientation of the voxel centroids. Extents come from measured points within each voxel.
    double yaw = 0.5*std::atan2(2*(xy-x*y/hits),xx-yy-(x*x-y*y)/hits);
    const auto c = std::cos(yaw), s = std::sin(yaw);
    double loX = 100, hiX = -100, loY = 100, hiY = -100;
    uint32_t measured = 0;
    for (const auto index : group)
    {
        const auto& cell = grid[index];
        measured += cell.hits;
        for (const auto px : {cell.lowX,cell.highX})
            for (const auto py : {cell.lowY,cell.highY})
            {
                const auto a = px*c+py*s, b = -px*s+py*c;
                loX = std::min(loX,a); hiX = std::max(hiX,a);
                loY = std::min(loY,b); hiY = std::max(hiY,b);
            }
    }
    const auto a = (loX+hiX)/2, b = (loY+hiY)/2;
    auto length = hiX-loX, width = hiY-loY;
    if (width > length)
    {
        std::swap(width,length);
        yaw += 1.5707963267948966;
    }
    return {float(a*c-b*s),float(a*s+b*c),(loZ+hiZ)/2,float(length),float(width),hiZ-loZ,float(yaw),measured};
}

using Histogram = std::array<uint32_t,GROUND_BINS>;
int floorBin(const Histogram& histogram, int fallback)
{
    const auto largest = std::max_element(histogram.begin(),histogram.end());
    return *largest >= 7 ? static_cast<int>(largest-histogram.begin()) : fallback;
}
} // namespace

Processed cloudResult(const Header& h)
{
    using Point = std::array<float,3>;
    constexpr auto stride = 6*sizeof(float);
    if (h.bytes % stride) throw std::runtime_error("point layout requires six float32 fields per row");

    std::array<Histogram,GROUND_NX*GROUND_NY> tiles{};
    Histogram global{};
    for (uint32_t i = 0; i < h.bytes; i += stride)
    {
        const auto p = at<Point>(h,i);
        if (!inside(p[0],p[1],p[2]) || p[1] >= GRID_HALF_WIDTH || p[2] < GROUND_MIN
            || p[2] >= GROUND_MIN+GROUND_BINS*GROUND_STEP) continue;
        const auto x = static_cast<int>((p[0]+GRID_BACK)/(VOXEL*GROUND_BLOCK));
        const auto y = static_cast<int>((p[1]+GRID_HALF_WIDTH)/(VOXEL*GROUND_BLOCK));
        const auto z = static_cast<int>((p[2]-GROUND_MIN)/GROUND_STEP);
        if (z >= GROUND_BINS) continue;
        ++tiles[x*GROUND_NY+y][z];
        ++global[z];
    }
    const auto floor = floorBin(global,8);
    std::array<float,GROUND_NX*GROUND_NY> ground{};
    for (size_t i = 0; i < ground.size(); ++i)
    {
        const auto bin = floorBin(tiles[i],floor);
        const auto local = std::max(floor-3,std::min(floor+3,bin));
        ground[i] = GROUND_MIN+(local+0.5f)*GROUND_STEP;
    }

    std::vector<Voxel> grid(NX*NY);
    struct HeightCell { uint32_t hits=0; float top=0; };
    std::array<HeightCell,GRID_FORWARD*GRID_LATERAL> heights{};
    uint64_t aboveGround = 0;
    for (uint32_t i = 0; i < h.bytes; i += stride)
    {
        const auto p = at<Point>(h,i);
        const auto x = p[0], y = p[1], z = p[2];
        if (!inside(x,y,z) || y >= GRID_HALF_WIDTH || (x >= -1.5f && x < 6.1f && std::abs(y) < 1.65f)) continue;
        const auto ix = static_cast<int>((x+GRID_BACK)/VOXEL);
        const auto iy = static_cast<int>((y+GRID_HALF_WIDTH)/VOXEL);
        const auto relative = z-ground[(ix/GROUND_BLOCK)*GROUND_NY+iy/GROUND_BLOCK];
        auto& height = heights[(ix/2)*GRID_LATERAL+iy/2];
        ++height.hits;
        height.top = std::max(height.top,relative > 0.28f ? relative : 0.0f);
        if (relative < 0.27f || relative > 4.5f) continue;
        ++aboveGround;
        grid[ix*NY+iy].add(x,y,z);
    }

    std::vector<bool> visited(grid.size());
    std::vector<Box3d> boxes;
    std::vector<int> group;
    for (int index = 0; index < NX*NY; ++index)
    {
        if (visited[index] || grid[index].hits < 2) continue;
        group.assign(1,index);
        visited[index] = true;
        for (size_t i = 0; i < group.size(); ++i)
        {
            const auto x = group[i]/NY, y = group[i]%NY;
            const auto& current = grid[group[i]];
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                {
                    const auto ix = x+dx, iy = y+dy;
                    if (ix < 0 || ix >= NX || iy < 0 || iy >= NY) continue;
                    const auto neighbor = ix*NY+iy;
                    const auto& cell = grid[neighbor];
                    if (visited[neighbor] || cell.hits < 2
                        || current.lowZ > cell.highZ+0.65f || cell.lowZ > current.highZ+0.65f) continue;
                    visited[neighbor] = true;
                    group.push_back(neighbor);
                }
        }
        if (group.size() > 180) continue;
        auto box = fitBox(group,grid);
        if (box.points < 8 || box.height < 0.25f || box.length < 0.15f || box.length > 14 || box.width > 5.5f)
            continue;
        boxes.push_back(box);
    }
    std::stable_sort(boxes.begin(),boxes.end(),[](const Box3d& a,const Box3d& b) { return a.x*a.x+a.y*a.y < b.x*b.x+b.y*b.y; });
    if (boxes.size() > MAX_BOXES) boxes.resize(MAX_BOXES);

    Processed result;
    result.format = CLOUD_FORMAT;
    float nearest = FRONT_LIMIT_M;
    for (const auto& box : boxes)
        if (box.x >= FRONT_START_M && std::abs(box.y) <= FRONT_HALF_WIDTH_M+box.width/2)
            nearest = std::min(nearest,box.x);
    CloudMeta meta{0,static_cast<uint32_t>(boxes.size())};
    result.detail.reserve(sizeof(meta)+heights.size()*sizeof(SpatialPoint)+boxes.size()*sizeof(Box3d));
    appendBytes(result.detail,&meta,sizeof(meta));
    for (int x = 0; x < GRID_FORWARD; ++x)
        for (int y = 0; y < GRID_LATERAL; ++y)
        {
            const auto& cell = heights[x*GRID_LATERAL+y];
            if (cell.hits < 3) continue;
            const SpatialPoint point{x-GRID_BACK+0.5f,y-GRID_HALF_WIDTH+0.5f,cell.top,float(cell.hits)};
            appendBytes(result.detail,&point,sizeof(point));
            ++meta.cells;
        }
    std::memcpy(result.detail.data(),&meta,sizeof(meta));
    appendBytes(result.detail,boxes.data(),boxes.size()*sizeof(Box3d));
    result.summary = {aboveGround,nearest == FRONT_LIMIT_M ? -1.0 : nearest,double(h.bytes/stride),double(meta.cells)};
    return result;
}

RadarCalibration::RadarCalibration(const std::string& text)
{
    std::istringstream input(text);
    std::string version;
    if (!(input >> version) || version!="DVCAL02") return;
    double field=0;
    for (int i=0;i<16;++i)
        if (!(input >> field) || !std::isfinite(field)) throw std::runtime_error("invalid camera calibration");
    for (auto& value:egoFromRadar)
        if (!(input >> value) || !std::isfinite(value)) throw std::runtime_error("invalid radar calibration");
    if (input >> version) throw std::runtime_error("extra calibration fields");
    valid=true;
}

Processed radarResult(const Header& h,const RadarCalibration& calibration)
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
                appendBytes(result.detail,&item,sizeof(item));
            }
        }
        result.summary = {kept,std::isfinite(nearest) ? nearest : -1,std::isfinite(strongest) ? strongest : 0,double(n)};
        return result;
    }

    const auto image = decodeCamera(h);
    if (image.width < 100 || image.height < 2)
        throw std::runtime_error("invalid Navtech polar scan");
    const double resolution=image.width>=6800 ? 0.0438 : 0.0596;
    if (calibration.valid)
    {
        const auto& transform=calibration.egoFromRadar;
        const unsigned first=11+static_cast<unsigned>(std::ceil((1.5+0.31)/resolution));
        const unsigned last=std::min(image.width-1,11+static_cast<unsigned>((66+0.31)/resolution));
        if (first+2>=last) throw std::runtime_error("invalid range extent in Navtech scan");
        std::array<uint32_t,256> histogram{};
        uint32_t count=0;
        for (unsigned row=0;row<image.height;row+=2)
            for (unsigned col=first;col<last;++col)
            {
                ++histogram[image.pixels[row*image.width+col]];
                ++count;
            }
        uint32_t below=0;
        unsigned threshold=0;
        while (threshold<255 && below<count*0.97) below+=histogram[threshold++];
        threshold=std::max(24U,threshold);
        uint32_t kept=0;
        double nearest=std::numeric_limits<double>::infinity();
        unsigned maximum=0;
        for (unsigned row=0;row<image.height;row+=2)
        {
            const auto* ray=image.pixels.data()+row*image.width;
            const auto angle=(unsigned(ray[8])+256U*unsigned(ray[9]))*3.141592653589793/2800;
            const auto c=std::cos(angle),s=std::sin(angle);
            std::vector<unsigned> peaks;
            for (unsigned col=first;col<last;++col)
                if (ray[col]>=threshold && ray[col]>ray[col-1] && ray[col]>=ray[col+1]) peaks.push_back(col);
            std::stable_sort(peaks.begin(),peaks.end(),[&](unsigned a,unsigned b) { return ray[a]>ray[b]; });
            std::array<unsigned,6> selected{};
            size_t n=0;
            for (const auto col:peaks)
            {
                if (n==selected.size()) break;
                if (std::any_of(selected.begin(),selected.begin()+n,[col](unsigned other) {
                        return (col>other ? col-other : other-col)<7;
                    })) continue;
                selected[n++]=col;
                const auto range=(col-11)*resolution-0.31;
                const auto x=range*c,y=range*s;
                const SpatialPoint item{float(transform[0]*x+transform[1]*y+transform[9]),
                                        float(transform[3]*x+transform[4]*y+transform[10]),
                                        float(transform[6]*x+transform[7]*y+transform[11]),float(ray[col])/255};
                appendBytes(result.detail,&item,sizeof(item));
                nearest=std::min(nearest,range);
                maximum=std::max(maximum,unsigned(ray[col]));
                ++kept;
            }
        }
        result.format=RADAR_POWER_MAGIC;
        result.summary={kept,kept ? nearest : -1,double(maximum),double(image.height)};
        return result;
    }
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
            const auto range=(col-11)*resolution-0.31;
            if (range>66 || row%2 || col%4 || p <= 180 || result.detail.size() >= 4800*sizeof(SpatialPoint))
                continue;
            const auto x=range*std::cos(angle),y=range*std::sin(angle);
            const SpatialPoint item{float(x),float(y),0,float(p)/255};
            appendBytes(result.detail,&item,sizeof(item));
        }
    }
    result.summary = {count,maximum ? maxBin*resolution-0.31 : -1,double(maximum),double(image.height)};
    return result;
}
} // namespace drive
