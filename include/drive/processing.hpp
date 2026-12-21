#pragma once

#include "drive/core.hpp"
#include "drive/scene.hpp"
#include <algorithm>
#include <array>
#include <cstring>

namespace drive
{
struct Processed
{
    Result summary{};
    std::vector<unsigned char> detail;
    uint32_t format = 0;
    uint64_t inferenceNs = 0, inferenceStartNs = 0;
};

constexpr uint32_t VISION_FORMAT = 0x32534956;
constexpr uint32_t CLOUD_FORMAT = 0x33484344;
constexpr size_t MAX_BOXES = 72;

struct Detection
{
    float left, top, right, bottom, score;
    int32_t label; // COCO contiguous index
};

struct VisionMeta
{
    uint32_t width, height, previewWidth, previewHeight, count, modelEnabled;
};

struct Box3d
{
    float x, y, z, length, width, height, yaw; // z is the center in the frame's ego coordinates
    uint32_t points;
};

struct CloudMeta { uint32_t points, boxes; };

class VisionDetector
{
  public:
    VisionDetector(const std::string& model, unsigned threads, float threshold);
    ~VisionDetector();
    Processed process(const Header& header);
  private:
    class Impl;
    std::unique_ptr<Impl> model_;
};

// Roadside detections are displayed in the camera view, never associated with moving tracks.
inline bool roadside(int label) { return label==9 || label==11; }

inline const char* labelName(int label)
{
    switch (label)
    {
    case 0: return "person";
    case 1: return "bicycle";
    case 2: return "car";
    case 3: return "motorcycle";
    case 5: return "bus";
    case 7: return "truck";
    case 9: return "traffic_light";
    case 11: return "stop_sign";
    default: return "obstacle";
    }
}

inline float intersectionOverUnion(const Detection& a, const Detection& b)
{
    const auto overlap = std::max(0.0f, std::min(a.right,b.right) - std::max(a.left,b.left))
                       * std::max(0.0f, std::min(a.bottom,b.bottom) - std::max(a.top,b.top));
    return overlap > 0 ? overlap / ((a.right-a.left)*(a.bottom-a.top)+(b.right-b.left)*(b.bottom-b.top)-overlap) : 0;
}

inline void appendBytes(std::vector<unsigned char>& output, const void* data, size_t size)
{
    if (size)
    {
        const auto* begin = static_cast<const unsigned char*>(data);
        output.insert(output.end(), begin, begin + size);
    }
}

template<class T>
T readValue(const void* data, size_t length, size_t offset = 0)
{
    if (offset > length || length - offset < sizeof(T)) throw std::runtime_error("short application message");
    T value;
    std::memcpy(&value, static_cast<const unsigned char*>(data) + offset, sizeof(T));
    return value;
}

Processed cloudResult(const Header& header);
struct RadarCalibration
{
    explicit RadarCalibration(const std::string& text = {});
    std::array<double,12> egoFromRadar{};
    bool valid = false;
};
Processed radarResult(const Header& header,const RadarCalibration& calibration);
} // namespace drive
