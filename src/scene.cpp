#include "drive/scene.hpp"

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
    if (ns() - lastSnapshot_ >= 180000000)
        flush();
}

void SceneSink::flush()
{
    if (frames_.empty())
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
}
} // namespace drive
