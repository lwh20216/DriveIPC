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

// One contiguous string, written to both the atomic snapshot and the archive.
void base64(std::ostream& out,const unsigned char* bytes,size_t count)
{
    constexpr char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string result((count+2)/3*4,'=');
    for (size_t i=0,j=0;i<count;i+=3,j+=4)
    {
        const uint32_t word=(bytes[i]<<16) | (i+1<count ? bytes[i+1]<<8 : 0) | (i+2<count ? bytes[i+2] : 0);
        result[j]=alphabet[word>>18];
        result[j+1]=alphabet[(word>>12)&63];
        if (i+1<count) result[j+2]=alphabet[(word>>6)&63];
        if (i+2<count) result[j+3]=alphabet[word&63];
    }
    out << result;
}

void geometry(std::ostream& out, const std::vector<unsigned char>& body, size_t start, size_t end)
{
    static_assert(sizeof(SpatialPoint)==16 && sizeof(float)==4,"XYZI wire layout");
    if (start > end || end > body.size() || (end-start) % sizeof(SpatialPoint))
        throw std::runtime_error("invalid geometry result length");
    out << ",\"point_count\":" << (end-start)/16 << ",\"points_f32le\":\"";
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    std::vector<unsigned char> little(body.begin()+start,body.begin()+end);
    for (auto i=little.begin();i!=little.end();i+=4) std::reverse(i,i+4);
    base64(out,little.data(),little.size());
#else
    base64(out,body.data()+start,end-start);
#endif
    out << '"';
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
    const auto end = begin+meta.points*sizeof(SpatialPoint);
    if (meta.points > MAX_PREVIEW_POINTS || meta.boxes > MAX_BOXES || end+meta.boxes*sizeof(Box3d) != body.size())
        throw std::runtime_error("invalid cloud result length");
    geometry(out,body,begin,end);
    out << ",\"point_format\":\"xyzi\",\"valid_points\":" << readValue<Result>(body.data(),body.size()).c
        << ",\"obstacles\":[";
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
    if (!meta.previewWidth || meta.previewWidth > 600 || !meta.previewHeight || meta.previewHeight > 600
        || meta.count > MAX_BOXES || offset+2 > body.size() || body[offset]!=0xff || body[offset+1]!=0xd8)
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
    out << "],\"thumbnail\":{\"w\":" << meta.previewWidth << ",\"h\":" << meta.previewHeight << ",\"jpeg_b64\":\"";
    base64(out,body.data()+offset,body.size()-offset);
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
    if (meta.flags & SYNC_POSE)
        out << ",\"ego\":[" << meta.ego.x << ',' << meta.ego.y << ',' << meta.ego.yaw << ']';
    if (meta.flags & SYNC_FOV)
        out << ",\"camera_fov\":[" << meta.cameraX << ',' << meta.cameraY << ',' << meta.leftYaw << ',' << meta.rightYaw << ']';
    if (meta.flags & SYNC_RADAR_POSE)
        out << ",\"radar_pose\":[" << meta.radarPose.x << ',' << meta.radarPose.y << ',' << meta.radarPose.yaw << ']';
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
        if (item.flags & TRACK_CAMERA)
        {
            number(out,item.score);
            out << ",\"detection_index\":" << item.detectionIndex;
        }
        else out << "null";
        out << ",\"radar_power\":";
        if (item.flags & TRACK_RADAR) number(out,item.radarValue); else out << "null";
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
    if (header.bytes > 512 * 1024)
        throw std::runtime_error("oversized scene result");
    auto old = frames_.find(header.stream);
    if (old != frames_.end() && header.utcUs < old->second.utc)
    {
        frames_.clear(); // Start a new cycle when the recorded timeline wraps.
        history_.clear();
        pathHistory_.clear();
    }
    else if (old != frames_.end() && (header.stream==Kind::Vision || header.stream==Kind::Cloud ||
                                      header.stream==Kind::RadarResult))
    {
        auto& past=history_[header.stream];
        past[old->second.utc]=std::move(old->second);
        if (past.size()>16) past.erase(past.begin());
    }
    if (header.stream==Kind::Pose)
    {
        const auto sample=readValue<Motion>(bytes(header),header.bytes);
        if (!sample.deltaUs || (!pathHistory_.empty() && header.utcUs-pathHistory_.back().stamp>300000))
            pathHistory_.clear();
        if (pathHistory_.empty() || header.utcUs-pathHistory_.back().stamp>=100000)
            pathHistory_.push_back({header.utcUs,sample.pose.x,sample.pose.y});
        if (pathHistory_.size()>160) pathHistory_.pop_front();
    }
    const auto* data = bytes(header);
    frames_[header.stream] = {header.sequence, header.utcUs, header.reserved,
                              std::vector<unsigned char>(data, data + header.bytes)};
    dirty_=true;
}

void SceneSink::refresh()
{
    if (!dirty_) return;
    const auto elapsed=ns()-lastSnapshot_;
    if (elapsed<100000000) return;
    // The rule consumer normally follows Tracks by a fraction of a cycle.
    // Defer a mismatched snapshot without blocking dispatch or hiding a stalled rule process.
    const auto tracks=frames_.find(Kind::Tracks), decision=frames_.find(Kind::Decision);
    if (elapsed<150000000 && tracks!=frames_.end() &&
        (decision==frames_.end() || decision->second.sequence!=tracks->second.sequence ||
         decision->second.utc!=tracks->second.utc)) return;
    flush();
}

void SceneSink::flush()
{
    if (!dirty_ || frames_.empty())
        return;
    const auto temp = path_ + ".partial";
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(12) << "{\"schema\":4,\"observer_pid\":" << ::getpid() << ",\"streams\":{";
    // Anchor the display to one fused LiDAR frame. Every secondary sample
    // carries its actual timestamp even when the matching history has expired.
    const auto fused=frames_.find(Kind::Tracks);
    std::map<Kind,uint64_t> targets;
    if (fused!=frames_.end())
    {
        const auto& body=fused->second.body;
        const auto meta=readValue<TrackMeta>(body.data(),body.size());
        targets={{Kind::Cloud,fused->second.utc},{Kind::Vision,meta.cameraUs},{Kind::RadarResult,meta.radarUs}};
    }
    bool first = true;
    for (const auto& item : frames_)
    {
        const auto type = item.first;
        const auto target=targets.find(type);
        const auto& past=history_[type];
        const auto match=target!=targets.end() ? past.find(target->second) : past.end();
        const auto& entry=match==past.end() ? item.second : match->second;
        if (!first) out << ',';
        first = false;
        out << '"' << name(type) << "\":{\"seq\":" << entry.sequence << ",\"utc_us\":" << entry.utc;
        if (type == Kind::Pose)
        {
            const auto sample=readValue<Motion>(entry.body.data(),entry.body.size());
            const auto& pose=sample.pose;
            out << ",\"distance_m\":" << sample.distance << ",\"delta_us\":" << sample.deltaUs
                << ",\"yaw_rate_rad_s\":";
            if (sample.deltaUs) number(out,sample.yawRate); else out << "null";
            out << ",\"history\":[";
            bool comma=false;
            for (const auto& point:pathHistory_)
            {
                if (fused!=frames_.end() && point.stamp>fused->second.utc) break;
                if (comma) out << ',';
                out << '[' << point.x << ',' << point.y << ']';
                comma=true;
            }
            out << ']';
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
                out << ",\"calibrated\":" << (entry.format==RADAR_POWER_MAGIC ? "true" : "false");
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
    out << '}';
    out << "}\n";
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
