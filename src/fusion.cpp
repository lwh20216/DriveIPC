#include "drive/fusion.hpp"
#include "drive/replay.hpp"

#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <sstream>
#include <tuple>

namespace drive
{
namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr uint64_t CAMERA_WINDOW = 70000, RADAR_WINDOW = 55000, POSE_WINDOW = 45000, MAX_WAIT = 600000;
static_assert(sizeof(TrackMeta) == 136 && sizeof(Track) == 68 && sizeof(Decision) == 40, "perception wire layout");

uint64_t distanceUs(uint64_t a, uint64_t b) { return a > b ? a-b : b-a; }

struct Vec
{
    double x = 0, y = 0, z = 0;
    Vec operator+(Vec b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vec operator*(double k) const { return {x*k,y*k,z*k}; }
};

Vec rotate(Vec p, double angle)
{
    const auto c = std::cos(angle), s = std::sin(angle);
    return {p.x*c-p.y*s,p.x*s+p.y*c,p.z};
}
Vec translation(const Vehicle& pose) { return {pose.x,pose.y,pose.z}; }
Vec toWorld(const Vehicle& pose, Vec p) { return translation(pose)+rotate(p,pose.yaw); }
Vec toEgo(const Vehicle& pose, Vec p) { return rotate(p-translation(pose),-pose.yaw); }

struct CameraCalibration
{
    explicit CameraCalibration(const std::string& text)
    {
        if (text.empty()) return;
        std::istringstream input(text);
        std::string version, extra;
        input >> version;
        if ((version != "DVCAL01" && version != "DVCAL02") || !(input >> fx >> fy >> cx >> cy) || fx <= 0 || fy <= 0)
            throw std::runtime_error("invalid camera intrinsics");
        for (auto& v : rotation)
            if (!(input >> v) || !std::isfinite(v)) throw std::runtime_error("invalid camera extrinsics");
        if (!(input >> origin.x >> origin.y >> origin.z)
            || !std::isfinite(origin.x) || !std::isfinite(origin.y) || !std::isfinite(origin.z)
            || !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(fx) || !std::isfinite(fy))
            throw std::runtime_error("invalid camera calibration");
        if (version=="DVCAL02") RadarCalibration{text};
        else if (input >> extra) throw std::runtime_error("extra camera calibration fields");
        for (int row = 0; row < 3; ++row)
            for (int other = row; other < 3; ++other)
            {
                double dot = 0;
                for (int col = 0; col < 3; ++col) dot += rotation[3*row+col]*rotation[3*other+col];
                if (std::abs(dot-(row == other ? 1.0 : 0.0)) > 0.005)
                    throw std::runtime_error("camera rotation is not orthonormal");
            }
        const auto& r = rotation;
        const auto det = r[0]*(r[4]*r[8]-r[5]*r[7])-r[1]*(r[3]*r[8]-r[5]*r[6])+r[2]*(r[3]*r[7]-r[4]*r[6]);
        if (std::abs(det-1) > 0.005) throw std::runtime_error("invalid camera handedness");
        valid = true;
    }

    Detection project(const Box3d& box, const Vehicle& lidarPose, const Vehicle& cameraPose, const VisionMeta& image) const
    {
        Detection result{float(image.width),float(image.height),0,0,0,-1};
        for (const auto a : {-0.5,0.5})
            for (const auto b : {-0.5,0.5})
                for (const auto c : {-0.5,0.5})
                {
                    const auto corner = rotate({a*box.length,b*box.width,c*box.height},box.yaw)+Vec{box.x,box.y,box.z};
                    const auto p = toEgo(cameraPose,toWorld(lidarPose,corner))-origin;
                    const auto depth = rotation[2]*p.x+rotation[5]*p.y+rotation[8]*p.z;
                    if (depth < 0.5) continue;
                    const auto u = fx*(rotation[0]*p.x+rotation[3]*p.y+rotation[6]*p.z)/depth+cx;
                    const auto v = fy*(rotation[1]*p.x+rotation[4]*p.y+rotation[7]*p.z)/depth+cy;
                    const auto x = float(std::max(0.0,std::min(double(image.width),u)));
                    const auto y = float(std::max(0.0,std::min(double(image.height),v)));
                    result.left = std::min(result.left,x); result.right = std::max(result.right,x);
                    result.top = std::min(result.top,y); result.bottom = std::max(result.bottom,y);
                }
        return result;
    }

    double fx = 0, fy = 0, cx = 0, cy = 0;
    std::array<double,9> rotation{};
    Vec origin{};
    bool valid = false;
};

template<class T>
struct Timed
{
    uint64_t stamp;
    T value;
};

template<class T>
const Timed<T>* nearest(const std::deque<Timed<T>>& queue, uint64_t stamp, uint64_t window)
{
    const Timed<T>* best = nullptr;
    auto delta = window;
    for (const auto& item : queue)
    {
        const auto gap = distanceUs(item.stamp,stamp);
        if (gap <= delta && (!best || gap < delta))
        {
            best = &item;
            delta = gap;
        }
        if (item.stamp >= stamp) break;
    }
    return best;
}

template<class T>
void append(std::deque<Timed<T>>& queue, uint64_t stamp, T value, size_t capacity)
{
    if (!queue.empty() && stamp < queue.back().stamp) throw std::runtime_error("perception timestamps went backwards");
    queue.push_back({stamp,std::move(value)});
    if (queue.size() > capacity) queue.pop_front();
}

// Only timestamps are indexed. A scheduled sample is never treated as
// received until its processed result arrives on the corresponding topic.
struct ReplayIndex
{
    struct Target { uint64_t stamp; bool valid; };
    struct Row { uint64_t cloud; Target camera, radar; };

    static Target closest(const std::vector<uint64_t>& times, uint64_t stamp, uint64_t window)
    {
        if (times.empty()) return {0,false};
        auto it = std::lower_bound(times.begin(),times.end(),stamp);
        if (it==times.end() || (it!=times.begin() && stamp-*std::prev(it)<=*it-stamp)) --it;
        return {*it,distanceUs(stamp,*it)<=window};
    }

    ReplayIndex(const Dataset& source, uint64_t offset, uint64_t duration)
        : range(source.events(),offset,duration)
    {
        std::vector<uint64_t> cameras, radars;
        for (const auto& e : source.events())
        {
            if (!range.contains(e.stamp)) continue;
            if (e.stream==Kind::Camera) cameras.push_back(e.stamp);
            if (e.stream==Kind::Radar) radars.push_back(e.stamp);
        }
        for (const auto& e : source.events())
            if (e.stream==Kind::Lidar && range.contains(e.stamp))
                rows.push_back({e.stamp,closest(cameras,e.stamp,CAMERA_WINDOW),closest(radars,e.stamp,RADAR_WINDOW)});
    }

    const Row* find(uint64_t stamp) const
    {
        if (stamp<range.origin) return nullptr;
        const auto key = range.origin+(stamp-range.origin)%range.period();
        const auto it = std::lower_bound(rows.begin(),rows.end(),key,
            [](const Row& row,uint64_t t) { return row.cloud<t; });
        return it!=rows.end() && it->cloud==key ? &*it : nullptr;
    }

    ReplayRange range;
    std::vector<Row> rows;
};

struct ImageDetections
{
    VisionMeta image{};
    std::vector<Detection> boxes;
};

struct RadarReturns
{
    std::vector<SpatialPoint> points;
};

struct TrackState
{
    Vec center, velocity;
    Box3d lastBox;
    uint64_t stamp;
    uint32_t id, hits;
};

bool boxValid(const Box3d& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(p.length) && std::isfinite(p.width) && std::isfinite(p.height) && std::isfinite(p.yaw) &&
           p.length > 0 && p.width >= 0 && p.height > 0;
}

struct Match
{
    double cost;
    size_t a, b;
    bool operator<(const Match& other) const { return std::tie(cost,a,b) < std::tie(other.cost,other.a,other.b); }
};

template<class T>
std::vector<T> readArray(const void* body, size_t offset, size_t count)
{
    std::vector<T> values(count);
    if (count) std::memcpy(values.data(),static_cast<const unsigned char*>(body)+offset,count*sizeof(T));
    return values;
}
} // namespace

bool validPose(const Vehicle& pose)
{
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.z)
        && std::isfinite(pose.speed) && pose.speed >= 0 && std::isfinite(pose.yaw);
}

class Fusion::Impl
{
  public:
    Impl(const std::string& calibration, const std::string& sync, const Dataset* source,
         uint64_t offset, uint64_t duration)
        : camera_(calibration), adaptive_(sync == "adaptive")
    {
        if (sync=="indexed" && source) index_=std::make_unique<ReplayIndex>(*source,offset,duration);
        else if (!adaptive_ && sync!="strict") throw std::runtime_error("expected strict, adaptive or indexed with replay input");
    }

    uint64_t waitNs() const
    {
        constexpr uint64_t normal = 50000000;
        if (!wakeNs_) return normal;
        const auto now = ns();
        return now >= wakeNs_ ? 0 : std::min(normal,wakeNs_-now);
    }

    void accept(const Header& h, const std::function<void(const FusionFrame&)>& publish)
    {
        const auto stream = inputIndex(h.stream);
        if (isEnd(h))
            ended_[stream] = true;
        else
        {
            if (ended_[stream] || (seen_[stream] && h.utcUs < newest_[stream]))
                throw std::runtime_error("invalid fusion stream order");
            newest_[stream] = h.utcUs;
            seen_[stream] = true;
            store(h);
        }
        drain(publish);
    }

    void drain(const std::function<void(const FusionFrame&)>& publish)
    {
        wakeNs_ = 0;
        while (!clouds_.empty())
        {
            const auto stamp = clouds_.front().source.utcUs;
            const auto* vision = nearest(visions_,stamp,CAMERA_WINDOW);
            const auto* radar = nearest(radars_,stamp,RADAR_WINDOW);
            // Inputs are ordered by acquisition time. Once a stream reaches the
            // reference, no later sample can be closer. The matching tolerances
            // filter candidates, they do not require one more 4 Hz radar scan.
            const auto lastPoseTime = std::max({stamp,vision ? vision->stamp : stamp,radar ? radar->stamp : stamp});
            bool cameraReady = readyAt(1,stamp), radarReady = readyAt(2,stamp);
            if (index_)
            {
                // Missing or dropped expected results retain strict watermark/EOS fallback.
                if (const auto* row=index_->find(stamp))
                {
                    const auto shift=stamp-row->cloud;
                    cameraReady |= !row->camera.valid || (vision && vision->stamp==row->camera.stamp+shift);
                    radarReady |= !row->radar.valid || (radar && radar->stamp==row->radar.stamp+shift);
                }
            }
            const bool poseReady = readyAt(3,lastPoseTime);
            const bool ready = cameraReady && radarReady && poseReady;
            if (!ready && newest_[0]-stamp < MAX_WAIT)
            {
                if (!adaptive_) break;
                // Parallel wall-clock budgets measured from this cloud's arrival.
                // A late stream may still contribute while another one is pending.
                const auto start = clouds_.front().queuedNs;
                const auto now = ns();
                const auto waitFor = [&](bool done,uint64_t budget) {
                    const auto due = start + budget;
                    if (!done && due > now && (!wakeNs_ || due < wakeNs_)) wakeNs_ = due;
                };
                waitFor(radarReady,80000000);
                waitFor(cameraReady,115000000);
                waitFor(poseReady,130000000);
                if (wakeNs_) break;
            }
            auto frame = std::move(clouds_.front());
            clouds_.pop_front();
            if (!ready) frame.meta.flags |= SYNC_DEADLINE;
            if (adaptive_)
            {
                if (radar && radar->stamp < stamp && (!radarReady || radar->stamp == previousRadar_))
                    frame.meta.flags |= SYNC_RADAR_REUSED;
                if (radar) previousRadar_ = radar->stamp;
            }
            frame.combineStartNs = ns();
            combine(frame);
            frame.combineNs = ns()-frame.combineStartNs;
            constexpr auto required = SYNC_CAMERA | SYNC_RADAR | SYNC_POSE | SYNC_RADAR_POSE;
            if (adaptive_ && (!ready || (frame.meta.flags & SYNC_RADAR_REUSED)
                              || (frame.meta.flags & required) != required))
                frame.meta.flags |= SYNC_DEGRADED;
            publish(frame);
        }
    }

  private:
    static size_t inputIndex(Kind stream)
    {
        switch (stream)
        {
        case Kind::Cloud: return 0;
        case Kind::Vision: return 1;
        case Kind::RadarResult: return 2;
        case Kind::Pose: return 3;
        default: throw std::runtime_error("unexpected fusion input");
        }
    }

    bool readyAt(size_t stream, uint64_t stamp) const
    {
        return ended_[stream] || (seen_[stream] && newest_[stream] >= stamp);
    }

    void store(const Header& h)
    {
        const auto* data = bytes(h);
        if (h.stream == Kind::Pose)
        {
            const auto pose = readValue<Motion>(data,h.bytes).pose;
            if (!validPose(pose)) throw std::runtime_error("invalid ego pose for fusion");
            append(poses_,h.utcUs,pose,512);
        }
        else if (h.stream == Kind::Vision)
        {
            const auto meta = readValue<VisionMeta>(data,h.bytes,sizeof(Result));
            const auto start = sizeof(Result)+sizeof(meta);
            const auto end = start+meta.count*sizeof(Detection);
            if (h.reserved != VISION_FORMAT || meta.count > MAX_BOXES || end > h.bytes)
                throw std::runtime_error("invalid vision output");
            append(visions_,h.utcUs,ImageDetections{meta,readArray<Detection>(data,start,meta.count)},64);
        }
        else if (h.stream == Kind::RadarResult)
        {
            const auto size = h.bytes >= sizeof(Result) ? h.bytes-sizeof(Result) : 0;
            if (h.reserved==RADAR_POWER_MAGIC && h.bytes>=sizeof(Result) && size % sizeof(SpatialPoint)==0
                && size/sizeof(SpatialPoint)<=4800)
                append(radars_,h.utcUs,RadarReturns{readArray<SpatialPoint>(data,sizeof(Result),size/sizeof(SpatialPoint))},128);
        }
        else
        {
            const auto meta = readValue<CloudMeta>(data,h.bytes,sizeof(Result));
            const auto start = sizeof(Result)+sizeof(meta)+meta.points*sizeof(SpatialPoint);
            if (h.reserved != CLOUD_FORMAT || meta.points > MAX_PREVIEW_POINTS || meta.boxes > MAX_BOXES
                || start+meta.boxes*sizeof(Box3d) != h.bytes)
                throw std::runtime_error("invalid point-cloud output");
            FusionFrame frame{h,{},{},ns()};
            for (const auto& box : readArray<Box3d>(data,start,meta.boxes))
                if (boxValid(box)) frame.tracks.push_back({box,0,0,0,0,0,-1,0,0,-1});
            clouds_.push_back(std::move(frame));
        }
    }

    bool interpolate(uint64_t stamp, Vehicle& pose, uint64_t& before, uint64_t& after) const
    {
        const auto upper = std::lower_bound(poses_.begin(),poses_.end(),stamp,
            [](const Timed<Vehicle>& item,uint64_t time) { return item.stamp < time; });
        if (upper != poses_.end() && upper->stamp == stamp)
        {
            before = after = stamp;
            pose = upper->value;
            return true;
        }
        if (upper != poses_.begin() && upper != poses_.end())
        {
            const auto& a = *std::prev(upper);
            const auto& b = *upper;
            if (stamp-a.stamp <= POSE_WINDOW && b.stamp-stamp <= POSE_WINDOW)
            {
                const auto amount = double(stamp-a.stamp)/(b.stamp-a.stamp);
                const auto blend = [amount](double x,double y) { return x+(y-x)*amount; };
                pose = {blend(a.value.x,b.value.x),blend(a.value.y,b.value.y),blend(a.value.z,b.value.z),
                        blend(a.value.speed,b.value.speed),
                        std::remainder(a.value.yaw+amount*std::remainder(b.value.yaw-a.value.yaw,2*PI),2*PI)};
                before = a.stamp; after = b.stamp;
                return true;
            }
        }
        const auto* near = nearest(poses_,stamp,18000);
        if (!near) return false;
        before = after = near->stamp;
        pose = near->value;
        return true;
    }

    void combine(FusionFrame& frame)
    {
        auto& meta = frame.meta;
        const auto time = frame.source.utcUs;
        meta.count = frame.tracks.size();
        if (camera_.valid) meta.flags |= SYNC_CALIBRATED;
        const auto* vision = nearest(visions_,time,CAMERA_WINDOW);
        const auto* radar = nearest(radars_,time,RADAR_WINDOW);
        if (vision) { meta.cameraUs = vision->stamp; meta.flags |= SYNC_CAMERA; }
        if (radar) { meta.radarUs = radar->stamp; meta.flags |= SYNC_RADAR; }
        if (!interpolate(time,meta.ego,meta.poseBeforeUs,meta.poseAfterUs)) return;
        meta.flags |= SYNC_POSE;
        uint64_t before = 0, after = 0;
        Vehicle cameraPose{};
        if (camera_.valid && (meta.flags & SYNC_CAMERA) && interpolate(vision->stamp,cameraPose,before,after))
        {
            associateCamera(frame.tracks,meta.ego,*vision,cameraPose);
            const auto origin = toEgo(meta.ego,toWorld(cameraPose,camera_.origin));
            const auto bearing = [&](double u) {
                const double x = (u-camera_.cx)/camera_.fx;
                const auto& r = camera_.rotation;
                return std::atan2(r[3]*x+r[5],r[0]*x+r[2])+cameraPose.yaw-meta.ego.yaw;
            };
            meta.cameraX=origin.x;
            meta.cameraY=origin.y;
            meta.leftYaw=bearing(0);
            meta.rightYaw=bearing(vision->value.image.width);
            meta.flags |= SYNC_FOV;
        }
        if (radar && interpolate(radar->stamp,meta.radarPose,before,after))
        {
            meta.flags |= SYNC_RADAR_POSE;
            associateRadar(frame.tracks,meta.ego,radar->value,meta.radarPose);
        }
        track(frame.tracks,meta.ego,time);
    }

    void associateCamera(std::vector<Track>& objects, const Vehicle& lidarPose,
                         const Timed<ImageDetections>& vision, const Vehicle& cameraPose) const
    {
        std::vector<Match> candidates;
        const auto& boxes = vision.value.boxes;
        for (size_t i = 0; i < objects.size(); ++i)
        {
            const auto projected = camera_.project(objects[i].box,lidarPose,cameraPose,vision.value.image);
            const auto area = (projected.right-projected.left)*(projected.bottom-projected.top);
            if (projected.right-projected.left < 4 || projected.bottom-projected.top < 4) continue;
            for (size_t j = 0; j < boxes.size(); ++j)
            {
                const auto& b = boxes[j];
                if (roadside(b.label)) continue;
                const auto iou = intersectionOverUnion(projected,b);
                const auto common = std::max(0.0f,std::min(b.right,projected.right)-std::max(b.left,projected.left))
                                  * std::max(0.0f,std::min(b.bottom,projected.bottom)-std::max(b.top,projected.top));
                if (iou >= 0.08f && common/area >= 0.42f)
                    candidates.push_back({-(iou+0.35*common/area)*b.score,i,j});
            }
        }
        std::sort(candidates.begin(),candidates.end());
        std::vector<bool> used(boxes.size());
        for (const auto& match : candidates)
        {
            auto& object = objects[match.a];
            if (object.flags & TRACK_CAMERA || used[match.b]) continue;
            used[match.b] = true;
            object.flags |= TRACK_CAMERA;
            object.detectionIndex = static_cast<int32_t>(match.b);
            object.label = boxes[match.b].label;
            object.score = boxes[match.b].score;
        }
    }

    static void associateRadar(std::vector<Track>& objects, const Vehicle& lidarPose,
                               const RadarReturns& radar,const Vehicle& radarPose)
    {
        struct Return { Vec position; float power; };
        std::vector<Return> returns;
        returns.reserve(radar.points.size());
        for (const auto& p : radar.points)
            returns.push_back({toEgo(lidarPose,toWorld(radarPose,{p.x,p.y,p.z})),p.value});
        std::vector<Match> candidates;
        for (size_t i = 0; i < objects.size(); ++i)
        {
            const auto& box = objects[i].box;
            const auto c = std::cos(box.yaw), s = std::sin(box.yaw);
            for (size_t j = 0; j < returns.size(); ++j)
            {
                const double x = returns[j].position.x-box.x, y = returns[j].position.y-box.y;
                const double along = std::abs(x*c+y*s), lateral = std::abs(-x*s+y*c);
                const double gateX = box.length/2+0.7, gateY = box.width/2+0.65;
                if (along<=gateX && lateral<=gateY)
                    candidates.push_back({std::hypot(along/gateX,lateral/gateY),i,j});
            }
        }
        std::sort(candidates.begin(),candidates.end());
        std::vector<bool> used(returns.size());
        for (const auto& match : candidates)
        {
            auto& object = objects[match.a];
            if (object.flags & TRACK_RADAR || used[match.b]) continue;
            used[match.b] = true;
            object.flags |= TRACK_RADAR;
            object.radarValue = returns[match.b].power;
        }
    }

    void track(std::vector<Track>& measurements, const Vehicle& ego, uint64_t time)
    {
        tracks_.erase(std::remove_if(tracks_.begin(),tracks_.end(),[&](const TrackState& t) { return time-t.stamp > 450000; }),
                      tracks_.end());
        std::vector<Vec> centers;
        for (const auto& m : measurements) centers.push_back(toWorld(ego,{m.box.x,m.box.y,m.box.z}));
        std::vector<Match> candidates;
        const auto dt = [time](const TrackState& t) { return (time-t.stamp)/1e6; };
        for (size_t i = 0; i < tracks_.size(); ++i)
        {
            const auto& state = tracks_[i];
            const auto predicted = state.center+state.velocity*dt(state);
            for (size_t j = 0; j < centers.size(); ++j)
            {
                const auto& box = measurements[j].box;
                const auto error = centers[j]-predicted;
                const auto gap = std::hypot(error.x,error.y);
                const auto change = std::abs(box.length-state.lastBox.length)+std::abs(box.width-state.lastBox.width);
                if (gap < 0.8+dt(state)*9+0.12*box.length && std::abs(error.z) < 1.4 && change < 4.5)
                    candidates.push_back({gap+0.23*change,i,j});
            }
        }
        std::sort(candidates.begin(),candidates.end());
        std::vector<bool> used(tracks_.size());
        for (const auto& match : candidates)
        {
            auto& measurement = measurements[match.b];
            auto& state = tracks_[match.a];
            if (used[match.a] || measurement.id) continue;
            used[match.a] = true;
            const auto elapsed = dt(state);
            const auto predicted = state.center+state.velocity*elapsed;
            const auto error = centers[match.b]-predicted;
            state.center = predicted+error*0.72;
            if (elapsed >= 0.02)
            {
                state.velocity = state.velocity+error*(0.18/elapsed);
                measurement.flags |= TRACK_VELOCITY;
            }
            state.lastBox = measurement.box;
            state.stamp = time;
            measurement.id = state.id;
            measurement.hits = ++state.hits;
            measurement.flags |= TRACK_CONFIRMED;
            const auto velocity = rotate(state.velocity,-ego.yaw);
            measurement.vx = velocity.x; measurement.vy = velocity.y;
        }
        for (size_t i = 0; i < measurements.size(); ++i)
        {
            auto& measurement = measurements[i];
            if (measurement.id) continue;
            measurement.id = nextId_++;
            measurement.hits = 1;
            tracks_.push_back({centers[i],{},measurement.box,time,measurement.id,1});
        }
    }

    CameraCalibration camera_;
    const bool adaptive_;
    std::unique_ptr<ReplayIndex> index_;
    uint64_t wakeNs_ = 0, previousRadar_ = 0;
    std::array<uint64_t,4> newest_{};
    std::array<bool,4> ended_{}, seen_{};
    std::deque<FusionFrame> clouds_;
    std::deque<Timed<Vehicle>> poses_;
    std::deque<Timed<ImageDetections>> visions_;
    std::deque<Timed<RadarReturns>> radars_;
    std::vector<TrackState> tracks_;
    uint32_t nextId_ = 1;
};

Fusion::Fusion(const std::string& calibration, const std::string& sync, const Dataset* source,
               uint64_t offset, uint64_t duration)
    : impl_(std::make_unique<Impl>(calibration,sync,source,offset,duration)) {}
uint64_t Fusion::waitNs() const { return impl_->waitNs(); }
void Fusion::expire(const std::function<void(const FusionFrame&)>& publish) { impl_->drain(publish); }
Fusion::~Fusion() = default;
void Fusion::accept(const Header& h, const std::function<void(const FusionFrame&)>& publish) { impl_->accept(h,publish); }

std::vector<Track> readTracks(const void* data, size_t size, const TrackMeta& meta)
{
    if (meta.count > MAX_BOXES || sizeof(meta)+meta.count*sizeof(Track) != size)
        throw std::runtime_error("invalid fused target list");
    return readArray<Track>(data,sizeof(meta),meta.count);
}

Decision decide(const TrackMeta& meta, const std::vector<Track>& tracks)
{
    Decision result{{0,-1,meta.ego.speed,-1},0,meta.flags};
    if (!(meta.flags & SYNC_POSE)) return result;
    result.summary.count = 1;
    for (const auto& target : tracks)
    {
        if (!(target.flags & TRACK_CONFIRMED)) continue;
        const auto& box = target.box;
        const auto lateral = std::abs(std::sin(box.yaw))*box.length/2 + std::abs(std::cos(box.yaw))*box.width/2;
        const auto forward = std::abs(std::cos(box.yaw))*box.length/2 + std::abs(std::sin(box.yaw))*box.width/2;
        if (box.x <= 5.8f || box.x > 60 || std::abs(box.y) > 1.65+lateral) continue;
        const auto range = std::max(0.0,box.x-5.8-forward);
        const auto closing = meta.ego.speed-target.vx;
        const auto ttc = (target.flags & TRACK_VELOCITY) && closing > 0.5 ? range/closing : -1.0;
        const auto warning = range < std::max(3.0,0.75*meta.ego.speed) || (range < 35 && ttc >= 0 && ttc < 2.2);
        const auto code = warning ? 2U : 1U;
        if (code < result.summary.count || (code == result.summary.count && result.summary.a >= 0 && range >= result.summary.a))
            continue;
        result = {{code,range,meta.ego.speed,ttc},target.id,meta.flags};
    }
    return result;
}
} // namespace drive
