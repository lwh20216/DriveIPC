#pragma once

#include "drive/processing.hpp"
#include <functional>

namespace drive
{
constexpr uint32_t TRACKS_FORMAT = 0x334b5254;
constexpr uint32_t TRACK_RADAR = 1U, TRACK_VELOCITY = 2U, TRACK_CAMERA = 4U, TRACK_CONFIRMED = 8U;
constexpr uint32_t SYNC_RADAR_POSE = 32U, SYNC_FOV = 64U;
constexpr uint32_t SYNC_POSE = 1U, SYNC_CAMERA = 2U, SYNC_RADAR = 4U, SYNC_CALIBRATED = 8U, SYNC_DEADLINE = 16U;

constexpr uint32_t SYNC_RADAR_REUSED = 128U, SYNC_DEGRADED = 256U;

struct TrackMeta
{
    uint64_t cameraUs, radarUs, poseBeforeUs, poseAfterUs;
    Vehicle ego, radarPose;
    uint32_t flags, count;
    float cameraX, cameraY, leftYaw, rightYaw; // rays in the reference LiDAR ego frame
};

struct Track
{
    Box3d box;
    float vx, vy, radarValue, score; // vx/vy are ego-oriented world velocity; radarValue is normalized echo power
    uint32_t id;
    int32_t label;
    uint32_t flags, hits;
    int32_t detectionIndex; // -1 without a camera match
};

struct FusionFrame
{
    Header source;
    TrackMeta meta;
    std::vector<Track> tracks;
    // Process-local monotonic times, never serialized into TrackMeta.
    uint64_t queuedNs = 0, combineStartNs = 0, combineNs = 0;
};

struct Decision
{
    Result summary;
    uint32_t trackId, flags;
};

class Fusion
{
  public:
    explicit Fusion(const std::string& calibration, const std::string& sync = "strict",
                    const Dataset* source = nullptr, uint64_t offsetUs = 0, uint64_t durationUs = 0);
    ~Fusion();
    uint64_t waitNs() const;
    void expire(const std::function<void(const FusionFrame&)>& publish);
    void accept(const Header& header, const std::function<void(const FusionFrame&)>& publish);
  private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

bool validPose(const Vehicle& pose);
Decision decide(const TrackMeta& meta, const std::vector<Track>& tracks);
std::vector<Track> readTracks(const void* data, size_t size, const TrackMeta& meta);
} // namespace drive
