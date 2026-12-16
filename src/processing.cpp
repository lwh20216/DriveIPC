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
    if (!h.bytes || h.bytes % stride) throw std::runtime_error("point layout requires six float32 fields per row");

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
        if (x >= GROUND_NX || y >= GROUND_NY || z >= GROUND_BINS) continue;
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
    // Select actual returns across the scan. Never replace them with grid-cell centers.
    std::vector<SpatialPoint> preview;
    preview.reserve(MAX_PREVIEW_POINTS);
    const auto sampleEvery = (h.bytes/stride + MAX_PREVIEW_POINTS-1)/MAX_PREVIEW_POINTS;
    uint32_t valid = 0;
    uint64_t aboveGround = 0;
    for (uint32_t i = 0; i < h.bytes; i += stride)
    {
        const auto p = at<Point>(h,i);
        const auto x = p[0], y = p[1], z = p[2];
        if (!inside(x,y,z) || y >= GRID_HALF_WIDTH || (x >= -1.5f && x < 6.1f && std::abs(y) < 1.65f)) continue;
        const auto ix = static_cast<int>((x+GRID_BACK)/VOXEL);
        const auto iy = static_cast<int>((y+GRID_HALF_WIDTH)/VOXEL);
        if (ix >= NX || iy >= NY) continue;
        const auto relative = z-ground[(ix/GROUND_BLOCK)*GROUND_NY+iy/GROUND_BLOCK];
        const float intensity = at<float>(h,i+3*sizeof(float));
        if (!std::isfinite(intensity)) continue;
        if (valid++ % sampleEvery == 0)
            preview.push_back({x,y,z,intensity});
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
    CloudMeta meta{static_cast<uint32_t>(preview.size()),static_cast<uint32_t>(boxes.size())};
    result.detail.reserve(sizeof(meta)+preview.size()*sizeof(SpatialPoint)+boxes.size()*sizeof(Box3d));
    appendBytes(result.detail,&meta,sizeof(meta));
    appendBytes(result.detail,preview.data(),preview.size()*sizeof(SpatialPoint));
    appendBytes(result.detail,boxes.data(),boxes.size()*sizeof(Box3d));
    result.summary = {aboveGround,nearest == FRONT_LIMIT_M ? -1.0 : nearest,double(h.bytes/stride),double(valid)};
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
    const auto image = decodeCamera(h);
    // Both supported sequences use the upgraded Navtech scan (11 bytes of
    // metadata per azimuth). A Cartesian preview is not a polar measurement.
    if (image.width != 6859 || image.height != 400)
        throw std::runtime_error("expected 400 x 6859 Navtech polar scan");
    constexpr double resolution=NAVTECH_BIN_M;
    if (!calibration.valid)
    {
        // Without extrinsics, report image dimensions only. No ego-frame peaks.
        result.summary={0,-1,0,double(image.height)};
        return result;
    }
    const auto& transform=calibration.egoFromRadar;
    // Range bins represent intervals. Keep both up/down chirps and mask
    // near-field returns. Neither chirp type alone is a radial velocity.
    const unsigned first=11+static_cast<unsigned>(std::ceil((2.5-NAVTECH_OFFSET_M)/resolution-.5));
    const unsigned last=std::min(image.width-1,11+static_cast<unsigned>((66-NAVTECH_OFFSET_M)/resolution));
    if (first+2>=last) throw std::runtime_error("invalid range extent in Navtech scan");
    std::array<uint32_t,256> histogram{};
    uint32_t count=0;
    for (unsigned row=0;row<image.height;++row)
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
    for (unsigned row=0;row<image.height;++row)
    {
        const auto* ray=image.pixels.data()+row*image.width;
        const auto encoder=unsigned(ray[8])+256U*unsigned(ray[9]);
        if (encoder>=5600 || (ray[10]!=0 && ray[10]!=255))
            throw std::runtime_error("invalid Navtech encoder or chirp type");
        const auto angle=encoder*3.141592653589793/2800;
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
            const auto range=(col-11+.5)*resolution+NAVTECH_OFFSET_M;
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
} // namespace drive
