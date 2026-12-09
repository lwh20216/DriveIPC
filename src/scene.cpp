#include "drive/scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <locale>
#include <stdexcept>
#include <sstream>
#include <unistd.h>

namespace drive
{
namespace
{
template<class T>
T copy(const std::vector<unsigned char>& body, size_t offset = 0)
{
    if (offset > body.size() || sizeof(T) > body.size() - offset)
        throw std::runtime_error("short scene result");
    T value{};
    std::memcpy(&value, body.data() + offset, sizeof(T));
    return value;
}

void number(std::ostream& out, double value)
{
    if (std::isfinite(value))
        out << value;
    else
        out << "null";
}

void geometry(std::ostream& out, const std::vector<unsigned char>& body)
{
    if ((body.size() - sizeof(Result)) % sizeof(SpatialPoint))
        throw std::runtime_error("invalid geometry result length");
    out << ",\"points\":[";
    for (size_t i = sizeof(Result); i < body.size(); i += sizeof(SpatialPoint))
    {
        if (i > sizeof(Result))
            out << ',';
        const auto item = copy<SpatialPoint>(body, i);
        out << '[';
        number(out, item.x); out << ',';
        number(out, item.y); out << ',';
        number(out, item.z); out << ',';
        number(out, item.value); out << ']';
    }
    out << ']';
}

struct Cluster
{
    double x,y,height,length,width,yaw;
    size_t cells;
};

Cluster fitCluster(const std::vector<int>& cells, double height)
{
    double x=0,y=0,xx=0,xy=0,yy=0;
    for (const auto id : cells)
    {
        const auto a=id/GRID_LATERAL-GRID_BACK+0.5;
        const auto b=id%GRID_LATERAL-GRID_HALF_WIDTH+0.5;
        x+=a; y+=b; xx+=a*a; xy+=a*b; yy+=b*b;
    }
    const auto n=static_cast<double>(cells.size());
    const auto yaw=0.5*std::atan2(2.0*(xy-x*y/n),xx-yy-(x*x-y*y)/n);
    const auto c=std::cos(yaw),s=std::sin(yaw);
    double loX=1e9,loY=1e9,hiX=-1e9,hiY=-1e9;
    for (const auto id : cells)
    {
        const auto a=id/GRID_LATERAL-GRID_BACK+0.5;
        const auto b=id%GRID_LATERAL-GRID_HALF_WIDTH+0.5;
        const auto u=a*c+b*s,v=-a*s+b*c;
        loX=std::min(loX,u); hiX=std::max(hiX,u);
        loY=std::min(loY,v); hiY=std::max(hiY,v);
    }
    const auto along=(loX+hiX)/2,lateral=(loY+hiY)/2;
    return {along*c-lateral*s,along*s+lateral*c,height,hiX-loX+1,hiY-loY+1,yaw,cells.size()};
}

void obstacles(std::ostream& out,const std::vector<unsigned char>& body)
{
    std::array<float,GRID_FORWARD*GRID_LATERAL> grid{};
    for (size_t offset=sizeof(Result); offset<body.size(); offset+=sizeof(SpatialPoint))
    {
        const auto point=copy<SpatialPoint>(body,offset);
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
            point.x<-7 || point.x>=61 || std::abs(point.y)>=17 || point.z<0.42f)
            continue;
        if (point.x>=-3 && point.x<FRONT_START_M && std::abs(point.y)<1.5f) continue;
        const auto x=int(point.x+GRID_BACK),y=int(point.y+GRID_HALF_WIDTH);
        grid[x*GRID_LATERAL+y]=point.z;
    }
    std::vector<Cluster> models;
    std::vector<int> pending;
    for (int cell=0; cell<static_cast<int>(grid.size()); ++cell)
    {
        if (grid[cell]==0) continue;
        double top=grid[cell];
        grid[cell]=0;
        pending.assign(1,cell);
        for (size_t i=0; i<pending.size(); ++i)
        {
            const auto x=pending[i]/GRID_LATERAL,y=pending[i]%GRID_LATERAL;
            for (const auto& step : {std::array<int,2>{-1,0},{1,0},{0,-1},{0,1}})
            {
                const auto a=x+step[0],b=y+step[1];
                if (a<0 || a>=GRID_FORWARD || b<0 || b>=GRID_LATERAL) continue;
                const auto adjacent=a*GRID_LATERAL+b;
                if (!grid[adjacent]) continue;
                top=std::max(top,double(grid[adjacent]));
                grid[adjacent]=0;
                pending.push_back(adjacent);
            }
        }
        if (pending.size()>36 || (pending.size()==1 && top<0.9)) continue;
        const auto model=fitCluster(pending,top);
        if (model.length<=10.0 && model.width<=5.0 && top<=3.9) models.push_back(model);
    }
    std::sort(models.begin(),models.end(),[](const auto& a,const auto& b) {
        return a.x*a.x+a.y*a.y < b.x*b.x+b.y*b.y;
    });
    out << ",\"height_grid\":true,\"obstacles\":[";
    for (size_t i=0; i<std::min<size_t>(36,models.size()); ++i)
    {
        if (i) out << ',';
        const auto& m=models[i];
        out << "{\"x\":" << m.x << ",\"y\":" << m.y << ",\"z\":0,\"h\":" << m.height
            << ",\"l\":" << m.length << ",\"w\":" << m.width << ",\"yaw\":" << m.yaw
            << ",\"cells\":" << m.cells << '}';
    }
    out << ']';
}

void preview(std::ostream& out, const std::vector<unsigned char>& body)
{
    if (body.size() == sizeof(Result))
        return;
    const auto dimensions = copy<PreviewSize>(body, sizeof(Result));
    const auto offset = sizeof(Result) + sizeof(PreviewSize);
    if (dimensions.width == 0 || dimensions.width > 320 || dimensions.height == 0 || dimensions.height > 240
        || static_cast<size_t>(dimensions.width) * dimensions.height != body.size() - offset)
        throw std::runtime_error("invalid vision preview");
    constexpr char hex[] = "0123456789abcdef";
    out << ",\"thumbnail\":{\"w\":" << dimensions.width << ",\"h\":" << dimensions.height << ",\"gray_hex\":\"";
    for (size_t index = offset; index < body.size(); ++index)
    {
        const auto color = body[index];
        out << hex[color >> 4] << hex[color & 15];
    }
    out << "\"}";
}
} // namespace

SceneSink::SceneSink(std::string path) : path_(std::move(path))
{
    if (path_.empty())
        throw std::runtime_error("scene subscriber requires --output");
}

void SceneSink::accept(const Header& header)
{
    auto old = frames_.find(header.stream);
    if (old != frames_.end() && header.utcUs < old->second.utc)
        frames_.clear(); // Start a new cycle when the recorded timeline wraps.
    if (header.bytes > 512 * 1024)
        throw std::runtime_error("oversized scene result");
    const auto* data = bytes(header);
    frames_[header.stream] = {header.sequence, header.utcUs, header.reserved,
                              std::vector<unsigned char>(data, data + header.bytes)};
    dirty_=true;
}

void SceneSink::refresh()
{
    if (dirty_ && ns()-lastSnapshot_>=100000000)
        flush();
}

void SceneSink::flush()
{
    if (!dirty_ || frames_.empty())
        return;
    const auto temp = path_ + ".partial";
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(12) << "{\"observer_pid\":" << ::getpid() << ",\"streams\":{";
    bool first = true;
    for (const auto& item : frames_)
    {
        const auto type = item.first;
        const auto& entry = item.second;
        if (!first) out << ',';
        first = false;
        out << '"' << name(type) << "\":{\"seq\":" << entry.sequence << ",\"utc_us\":" << entry.utc;
        if (type == Kind::Pose)
        {
            const auto pose = copy<Vehicle>(entry.body);
            const char* keys[] = {"x","y","z","speed","yaw"};
            const std::array<double,5> values{pose.x,pose.y,pose.z,pose.speed,pose.yaw};
            for (size_t i = 0; i < values.size(); ++i)
            {
                out << ",\"" << keys[i] << "\":";
                number(out,values[i]);
            }
        }
        else
        {
            const auto result = copy<Result>(entry.body);
            out << ",\"count\":" << result.count << ",\"a\":";
            number(out,result.a); out << ",\"b\":";
            number(out,result.b); out << ",\"c\":";
            number(out,result.c);
            if (type == Kind::RadarResult)
                out << ",\"radial_velocity\":" << (entry.format == RADAR_CLOUD_MAGIC ? "true" : "false");
            if (type == Kind::RadarResult || type == Kind::Cloud)
                geometry(out,entry.body);
            if (type == Kind::Cloud && entry.format == CLOUD_HEIGHT_MAGIC)
                obstacles(out,entry.body);
            if (type == Kind::Vision)
                preview(out,entry.body);
        }
        out << '}';
    }
    out << "}}\n";
    const auto row = out.str();
    std::ofstream snapshot(temp);
    snapshot << row;
    snapshot.close();
    if (!snapshot || std::rename(temp.c_str(), path_.c_str()) != 0)
        throw std::runtime_error("could not persist scene subscriber snapshot");
    const auto slash = path_.find_last_of('/');
    const auto directory = slash == std::string::npos ? std::string{} : path_.substr(0,slash+1);
    std::ofstream timeline(directory+"scene-history.jsonl",std::ios::app);
    timeline << row;
    if (!timeline)
        throw std::runtime_error("could not append scene subscriber timeline");
    lastSnapshot_ = ns();
    dirty_=false;
}
} // namespace drive
