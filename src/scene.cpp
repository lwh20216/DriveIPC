#include "drive/scene.hpp"
#include "drive/fusion.hpp"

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
void number(std::ostream& out, double value)
{
    if (std::isfinite(value))
        out << value;
    else
        out << "null";
}

void geometry(std::ostream& out, const std::vector<unsigned char>& body, size_t start, size_t end)
{
    if (start > end || end > body.size() || (end-start) % sizeof(SpatialPoint))
        throw std::runtime_error("invalid geometry result length");
    out << ",\"points\":[";
    for (size_t i = start; i < end; i += sizeof(SpatialPoint))
    {
        if (i > start) out << ',';
        const auto item = readValue<SpatialPoint>(body.data(),body.size(),i);
        out << '[';
        number(out,item.x); out << ',';
        number(out,item.y); out << ',';
        number(out,item.z); out << ',';
        number(out,item.value); out << ']';
    }
    out << ']';
}

void box(std::ostream& out, const Box3d& b)
{
    out << "{\"x\":"; number(out,b.x);
    out << ",\"y\":"; number(out,b.y);
    out << ",\"z\":"; number(out,b.z);
    out << ",\"l\":"; number(out,b.length);
    out << ",\"w\":"; number(out,b.width);
    out << ",\"h\":"; number(out,b.height);
    out << ",\"yaw\":"; number(out,b.yaw);
    out << ",\"points\":" << b.points;
}

void cloud(std::ostream& out, const std::vector<unsigned char>& body)
{
    const auto meta = readValue<CloudMeta>(body.data(),body.size(),sizeof(Result));
    const auto begin = sizeof(Result)+sizeof(meta);
    const auto end = begin+meta.cells*sizeof(SpatialPoint);
    if (meta.cells > GRID_FORWARD*GRID_LATERAL || meta.boxes > MAX_BOXES || end+meta.boxes*sizeof(Box3d) != body.size())
        throw std::runtime_error("invalid cloud result length");
    geometry(out,body,begin,end);
    out << ",\"height_grid\":true,\"obstacles\":[";
    for (size_t i = 0; i < meta.boxes; ++i)
    {
        if (i) out << ',';
        box(out,readValue<Box3d>(body.data(),body.size(),end+i*sizeof(Box3d)));
        out << '}';
    }
    out << ']';
}

void preview(std::ostream& out, const std::vector<unsigned char>& body)
{
    const auto meta = readValue<VisionMeta>(body.data(),body.size(),sizeof(Result));
    const auto start = sizeof(Result)+sizeof(meta);
    const auto offset = start+meta.count*sizeof(Detection);
    if (!meta.previewWidth || meta.previewWidth > 320 || !meta.previewHeight || meta.previewHeight > 240
        || meta.count > MAX_BOXES || offset+meta.previewWidth*meta.previewHeight != body.size())
        throw std::runtime_error("invalid vision preview");
    out << ",\"model\":" << (meta.modelEnabled ? "\"NanoDet\"" : "null")
        << ",\"image_w\":" << meta.width << ",\"image_h\":" << meta.height << ",\"detections\":[";
    for (size_t i = 0; i < meta.count; ++i)
    {
        if (i) out << ',';
        const auto d = readValue<Detection>(body.data(),body.size(),start+i*sizeof(Detection));
        out << "{\"class\":\"" << labelName(d.label) << "\",\"score\":"; number(out,d.score);
        out << ",\"left\":"; number(out,d.left);
        out << ",\"top\":"; number(out,d.top);
        out << ",\"right\":"; number(out,d.right);
        out << ",\"bottom\":"; number(out,d.bottom);
        out << '}';
    }
    constexpr char hex[] = "0123456789abcdef";
    out << "],\"thumbnail\":{\"w\":" << meta.previewWidth << ",\"h\":" << meta.previewHeight << ",\"gray_hex\":\"";
    for (size_t i = offset; i < body.size(); ++i)
        out << hex[body[i] >> 4] << hex[body[i] & 15];
    out << "\"}";
}

void tracks(std::ostream& out, const std::vector<unsigned char>& body)
{
    const auto meta = readValue<TrackMeta>(body.data(),body.size());
    out << ",\"flags\":" << meta.flags << ",\"pose_valid\":" << (meta.flags & SYNC_POSE ? "true" : "false")
        << ",\"camera_us\":" << meta.cameraUs << ",\"radar_us\":" << meta.radarUs
        << ",\"pose_before_us\":" << meta.poseBeforeUs << ",\"pose_after_us\":" << meta.poseAfterUs
        << ",\"speed\":";
    if (meta.flags & SYNC_POSE) number(out,meta.ego.speed); else out << "null";
    out << ",\"objects\":[";
    bool first = true;
    for (const auto& item : readTracks(body.data(),body.size(),meta))
    {
        if (!first) out << ',';
        first = false;
        box(out,item.box);
        out << ",\"id\":" << item.id << ",\"class\":\"" << labelName(item.label)
            << "\",\"hits\":" << item.hits << ",\"flags\":" << item.flags
            << ",\"score\":";
        if (item.flags & TRACK_CAMERA) number(out,item.score); else out << "null";
        out << ",\"radial_mps\":";
        if (item.flags & TRACK_DOPPLER) number(out,item.radarValue); else out << "null";
        out << ",\"radar_power\":";
        if ((item.flags & TRACK_RADAR) && !(item.flags & TRACK_DOPPLER)) number(out,item.radarValue); else out << "null";
        out << ",\"vx_mps\":";
        if (item.flags & TRACK_VELOCITY) number(out,item.vx); else out << "null";
        out << ",\"vy_mps\":";
        if (item.flags & TRACK_VELOCITY) number(out,item.vy); else out << "null";
        out << '}';
    }
    out << ']';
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
    out << std::setprecision(12) << "{\"schema\":2,\"observer_pid\":" << ::getpid() << ",\"streams\":{";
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
            const auto pose = readValue<Vehicle>(entry.body.data(),entry.body.size());
            const char* keys[] = {"x","y","z","speed","yaw"};
            const std::array<double,5> values{pose.x,pose.y,pose.z,pose.speed,pose.yaw};
            for (size_t i = 0; i < values.size(); ++i)
            {
                out << ",\"" << keys[i] << "\":";
                number(out,values[i]);
            }
        }
        else if (type == Kind::Tracks)
        {
            tracks(out,entry.body);
        }
        else
        {
            const auto result = readValue<Result>(entry.body.data(),entry.body.size());
            out << ",\"count\":" << result.count << ",\"a\":";
            number(out,result.a); out << ",\"b\":";
            number(out,result.b); out << ",\"c\":";
            number(out,result.c);
            if (type == Kind::RadarResult)
            {
                out << ",\"radial_velocity\":" << (entry.format == RADAR_CLOUD_MAGIC ? "true" : "false");
                geometry(out,entry.body,sizeof(Result),entry.body.size());
            }
            if (type == Kind::Cloud) cloud(out,entry.body);
            if (type == Kind::Vision) preview(out,entry.body);
            if (type == Kind::Decision)
            {
                const auto decision = readValue<Decision>(entry.body.data(),entry.body.size());
                out << ",\"track_id\":" << decision.trackId << ",\"ttc_s\":";
                if (result.c >= 0) number(out,result.c); else out << "null";
            }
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
    std::ofstream timeline(directory+"scene-history.jsonl",std::ios::binary|std::ios::ate|std::ios::app);
    const auto offset=timeline.tellp();
    timeline << row;
    timeline.close();
    if (!timeline)
        throw std::runtime_error("could not append scene subscriber timeline");
    uint64_t utc=0;
    for (const auto& entry:frames_) utc=std::max(utc,entry.second.utc);
    std::ofstream index(directory+"scene-history.index",std::ios::app);
    index << utc << '\t' << offset << '\n';
    index.close();
    if (!index) throw std::runtime_error("could not index scene subscriber timeline");
    lastSnapshot_ = ns();
    dirty_=false;
}
} // namespace drive
