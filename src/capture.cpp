#include "drive/core.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace drive
{
namespace
{
constexpr uint32_t MAX_CALIBRATION = 4096;
constexpr uint64_t MAX_SPAN_US = 24ULL * 60 * 60 * 1000000;
static_assert(sizeof(Header) == 40, "capture header layout");

class Capture final : public Dataset
{
  public:
    explicit Capture(const std::string& path) : input_(path, std::ios::binary | std::ios::ate)
    {
        const auto length = input_.tellg();
        if (length < 8) throw std::runtime_error("short or unreadable capture: " + path);
        input_.seekg(0);
        char signature[8]{};
        input_.read(signature, sizeof(signature));
        const bool legacy = std::memcmp(signature, "DRVLOG01", 8) == 0;
        if (!legacy)
        {
            uint32_t size = 0;
            if (std::memcmp(signature, "DRVLOG02", 8) || !readValue(size) || size > MAX_CALIBRATION)
                throw std::runtime_error("unknown capture format or invalid calibration size");
            calibration_.resize(size);
            if (size && !input_.read(&calibration_[0], size)) throw std::runtime_error("truncated capture calibration");
        }
        std::array<uint64_t,4> sequences{}, times{};
        while (input_.tellg() < length)
        {
            Header header{};
            if (!readValue(header) || header.magic != MAGIC || header.stream > Kind::State || header.bytes == 0
                || header.bytes > MAX_BYTES || header.sequence == 0 || header.utcUs > std::numeric_limits<uint64_t>::max()/1000)
                throw std::runtime_error("invalid frame header in capture " + path);
            const auto stream = static_cast<size_t>(header.stream);
            const auto offset = input_.tellg();
            if (length - offset < static_cast<std::streamoff>(header.bytes + sizeof(uint32_t)))
                throw std::runtime_error("truncated frame in capture " + path);
            if (header.sequence <= sequences[stream]) throw std::runtime_error("non-increasing capture sequence");
            if (!legacy && header.utcUs < times[stream]) throw std::runtime_error("non-increasing capture time");
            sequences[stream] = header.sequence;
            times[stream] = header.utcUs;
            if (events_.size() == 1000000) throw std::runtime_error("capture exceeds one million frames");
            events_.push_back({header.utcUs, header.stream, {}, header.bytes, header.sequence,
                               static_cast<uint64_t>(offset), header.reserved});
            input_.seekg(static_cast<std::streamoff>(header.bytes + sizeof(uint32_t)), std::ios::cur);
        }
        if (events_.empty()) throw std::runtime_error("empty capture " + path);
        // V3 used the same source timestamps on every loop. Put old loop boundaries on the replay timeline.
        if (legacy)
        {
            const auto stamps = std::minmax_element(events_.begin(), events_.end(), earlier);
            const auto period = stamps.second->stamp - stamps.first->stamp + 750000;
            std::array<uint64_t,4> prior{}, shifts{};
            for (auto& event : events_)
            {
                const auto stream = static_cast<size_t>(event.stream);
                if (prior[stream] > event.stamp) shifts[stream] += period;
                prior[stream] = event.stamp;
                if (shifts[stream] > MAX_SPAN_US) throw std::runtime_error("capture loop range exceeds 24 hours");
                event.stamp += shifts[stream];
            }
        }
        std::stable_sort(events_.begin(), events_.end(), earlier);
        if (events_.back().stamp - events_.front().stamp > MAX_SPAN_US)
            throw std::runtime_error("capture range exceeds 24 hours");
    }

    const std::vector<Event>& events() const override { return events_; }
    const std::string& calibration() const override { return calibration_; }
    void read(const Event& event, void* destination) const override
    {
        uint32_t crc = 0;
        input_.clear();
        input_.seekg(static_cast<std::streamoff>(event.offset));
        if (!input_.read(static_cast<char*>(destination), event.size) || !readValue(crc))
            throw std::runtime_error("cannot read capture payload");
        if (crc != fingerprint(destination, event.size))
            throw std::runtime_error(std::string("capture CRC mismatch for ") + name(event.stream)
                                     + " sequence " + std::to_string(event.sequence));
    }

  private:
    static bool earlier(const Event& a, const Event& b) { return a.stamp < b.stamp; }
    template<class T>
    bool readValue(T& value) const { return static_cast<bool>(input_.read(reinterpret_cast<char*>(&value), sizeof(value))); }

    mutable std::ifstream input_;
    std::string calibration_;
    std::vector<Event> events_;
};
} // namespace

std::string readCalibration(const std::string& path)
{
    errno = 0;
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input && errno == ENOENT) return {};
    const auto length = input.tellg();
    if (length < 0 || length > MAX_CALIBRATION) throw std::runtime_error("invalid calibration file: " + path);
    input.seekg(0);
    std::string calibration(static_cast<size_t>(length), '\0');
    if (length && !input.read(&calibration[0], length)) throw std::runtime_error("cannot read calibration: " + path);
    return calibration;
}

std::unique_ptr<Dataset> openCapture(const std::string& path) { return std::make_unique<Capture>(path); }

std::unique_ptr<Dataset> openSource(const std::string& manifest, const std::string& capture)
{
    if (manifest.empty() == capture.empty()) throw std::runtime_error("select one input with --manifest or --capture");
    return capture.empty() ? openManifest(manifest) : openCapture(capture);
}

CaptureWriter::CaptureWriter(const std::string& path, const std::string& calibration)
    : path_(path)
{
    if (path.empty()) throw std::runtime_error("record requires --output");
    if (calibration.size() > MAX_CALIBRATION) throw std::runtime_error("capture calibration exceeds size limit");
    output_.open(path + ".partial", std::ios::binary);
    if (!output_) throw std::runtime_error("cannot open capture output: " + path);
    const auto length = static_cast<uint32_t>(calibration.size());
    output_.write("DRVLOG02", 8);
    output_.write(reinterpret_cast<const char*>(&length), sizeof(length));
    output_.write(calibration.data(), length);
    if (!output_) throw std::runtime_error("cannot write capture header: " + path);
}

void CaptureWriter::append(const Header& header)
{
    const auto* data = bytes(header);
    const auto crc = fingerprint(data, header.bytes);
    output_.write(reinterpret_cast<const char*>(&header), sizeof(header));
    output_.write(reinterpret_cast<const char*>(data), header.bytes);
    output_.write(reinterpret_cast<const char*>(&crc), sizeof(crc));
    if (!output_) throw std::runtime_error("capture write failed: " + path_);
}

void CaptureWriter::finish()
{
    if (!output_.is_open()) return;
    output_.close();
    if (!output_ || std::rename((path_ + ".partial").c_str(), path_.c_str()) != 0)
        throw std::runtime_error("cannot finalize capture: " + path_);
}
} // namespace drive
