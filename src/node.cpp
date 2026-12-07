#include "drive/core.hpp"
#include "iceoryx_posh/popo/wait_set.hpp"
#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <iterator>
#include <limits>
#include <png.h>
#include <stdexcept>
#include <unistd.h>

using namespace drive;
namespace
{
iox::popo::PublisherOptions publishOptions(bool block)
{
    iox::popo::PublisherOptions opts;
    opts.subscriberTooSlowPolicy = block ? iox::popo::ConsumerTooSlowPolicy::WAIT_FOR_CONSUMER
                                        : iox::popo::ConsumerTooSlowPolicy::DISCARD_OLDEST_DATA;
    return opts;
}
iox::popo::SubscriberOptions subscribeOptions(const Options& args)
{
    iox::popo::SubscriberOptions opts;
    opts.queueCapacity = args.number("queue", 8, 1, 64);
    opts.queueFullPolicy = args.get("qos") == "block" ? iox::popo::QueueFullPolicy::BLOCK_PRODUCER
                                                    : iox::popo::QueueFullPolicy::DISCARD_OLDEST_DATA;
    return opts;
}

uint64_t gate(const std::string& path)
{
    if (path.empty()) return ns() + 500000000;
    const auto end = ns() + 20000000000ULL;
    while (running() && ns() < end)
    {
        uint64_t stamp = 0;
        if (std::ifstream(path) >> stamp) return stamp;
        waitUntil(ns() + 15000000);
    }
    if (!running()) return ns();
    throw std::runtime_error("start gate timeout");
}

void fillHeader(Header& h, Kind stream, uint64_t seq, uint64_t utc)
{
    h.stream = stream;
    h.sequence = seq;
    h.utcUs = utc;
    h.sentNs = ns();
}

void publisher(const Options& args, const std::string& session, Trace& log, bool stress)
{
    const auto stream = kind(args.get("stream", "stress"));
    iox::popo::UntypedPublisher publisher(topic(session, stream), publishOptions(args.get("qos") == "block"));
    std::unique_ptr<Dataset> dataset;
    std::vector<Event> frames;
    if (stress)
    {
        const auto hz = args.number("hz", 50, 1, 10000);
        const auto count = args.number("count", 400, 1, 500000);
        const auto length = args.number("bytes", 1024 * 1024, 1, MAX_BYTES);
        for (uint64_t i = 0; i < count; ++i) frames.push_back({i * 1000000 / hz, stream, {}, static_cast<uint32_t>(length)});
    }
    else
    {
        dataset = openManifest(args.get("manifest"));
        for (const auto& frame : dataset->events())
            if (frame.stream == stream) frames.push_back(frame);
    }
    if (frames.empty()) throw std::runtime_error("selected sensor has no events");
    std::cout << "READY " << name(stream) << std::endl;
    auto start = gate(args.get("gate"));
    const auto origin = dataset ? dataset->events().front().stamp : 0;
    const auto end = dataset ? dataset->events().back().stamp : frames.back().stamp;
    const auto loops = args.number("loops", 1, 1, 50);
    uint64_t seq = args.number("seq-base", 0, 0, 100000000);
    for (uint64_t loop = 0; loop < loops && running(); ++loop)
    {
        for (const auto& f : frames)
        {
            if (!running()) break;
            waitUntil(start + (f.stamp - origin) * 1000);
            if (!running()) break;
            ++seq;
            Loan packet(publisher, f.size);
            auto* head = packet.data();
            if (!head)
            {
                log.event("loan_failed", stream, seq, f.size);
                continue;
            }
            log.event("loan", stream, seq, f.size, 0, head);
            auto* target = const_cast<unsigned char*>(bytes(*head));
            if (dataset) dataset->read(f, target);
            else std::memset(target, static_cast<int>(seq & 255), f.size);
            fillHeader(*head, stream, seq, stress ? 0 : f.stamp);
            const auto sent = head->sentNs;
            log.event("publish", stream, seq, f.size, sent, head);
            packet.publish();
            log.event("publish_done", stream, seq, f.size, ns() - sent);
        }
        start += (end - origin + 200000) * 1000;
    }
}

struct Pixels
{
    png_image info{};
    std::vector<unsigned char> gray;
    explicit Pixels(const Header& h)
    {
        info.version = PNG_IMAGE_VERSION;
        if (!png_image_begin_read_from_memory(&info, bytes(h), h.bytes))
            throw std::runtime_error("invalid PNG frame");
        if (info.width > 5000 || info.height > 5000)
        {
            png_image_free(&info);
            throw std::runtime_error("PNG dimensions too large");
        }
        info.format = PNG_FORMAT_GRAY;
        gray.resize(PNG_IMAGE_SIZE(info));
        if (!png_image_finish_read(&info, nullptr, gray.data(), 0, nullptr))
        {
            png_image_free(&info);
            throw std::runtime_error("PNG decode failed");
        }
    }
    ~Pixels() { png_image_free(&info); }
};

Result vision(const Header& h)
{
    const Pixels png(h);
    uint64_t edge = 0, total = 0, samples = 0;
    for (unsigned y = 4; y < png.info.height; y += 4)
        for (unsigned x = 4; x < png.info.width; x += 4)
        {
            const auto p = png.gray[y * png.info.width + x];
            total += p;
            ++samples;
            edge += std::abs(int(p) - png.gray[y * png.info.width + x - 4]) > 28;
        }
    return {edge, samples ? double(total) / samples : 0, double(png.info.width), double(png.info.height)};
}

Result cloud(const Header& h)
{
    constexpr auto stride = 6 * sizeof(float);
    if (h.bytes % stride) throw std::runtime_error("Boreas point layout requires 6 float32 fields");
    uint64_t inSector = 0;
    auto nearest = std::numeric_limits<double>::infinity();
    for (uint32_t i = 0; i < h.bytes; i += stride)
    {
        std::array<float, 3> point{};
        std::memcpy(point.data(), bytes(h) + i, sizeof(point));
        const auto x = point[0], y = point[1], z = point[2];
        if (x > 1.0f && x < 60.0f && std::abs(y) < 1.8f && z > -1.25f && z < 1.9f)
        {
            ++inSector;
            nearest = std::min(nearest, double(x));
        }
    }
    return {inSector, std::isfinite(nearest) ? nearest : -1.0, double(h.bytes / stride), 0};
}

Result radar(const Header& h)
{
    const Pixels png(h);
    if (png.info.width < 100 || png.info.height < 2)
        throw std::runtime_error("invalid Navtech polar scan");
    uint64_t count = 0;
    int maximum = 0;
    int maxBin = 0;
    for (uint32_t row = 0; row < png.info.height; ++row)
        for (uint32_t col = 28; col < png.info.width; ++col)
        {
            const auto p = png.gray[row * png.info.width + col];
            if (p > 160) ++count;
            if (p > maximum) { maximum = p; maxBin = static_cast<int>(col) - 11; }
        }
    return {count, maxBin * 0.0596, double(maximum), double(png.info.height)};
}

template<class T>
T unpack(const Header& h)
{
    if (h.bytes != sizeof(T)) throw std::runtime_error("unexpected typed body size");
    T value{};
    std::memcpy(&value, bytes(h), sizeof(T));
    return value;
}

template<class T>
void emit(iox::popo::UntypedPublisher& publisher, Kind stream, const Header& input, const T& result, Trace& log)
{
    Loan loan(publisher, sizeof(T));
    if (!loan.data())
    {
        log.event("loan_failed", stream, input.sequence, sizeof(T));
        return;
    }
    auto& header = *loan.data();
    std::memcpy(const_cast<unsigned char*>(bytes(header)), &result, sizeof(T));
    fillHeader(header, stream, input.sequence, input.utcUs);
    log.event("publish", stream, header.sequence, header.bytes, header.sentNs, &header);
    loan.publish();
}

class Logic
{
  public:
    Logic(std::string role, Trace& trace, const Options& args, const std::string& session)
        : role_(std::move(role)), trace_(trace)
    {
        if (role_ == "record")
        {
            const auto target = args.get("output");
            record_.open(target, std::ios::binary);
            if (!record_) throw std::runtime_error("cannot open recording: " + target);
            record_.write("DRVLOG01", 8);
        }
        if (role_ == "vision") output_ = Kind::Vision;
        if (role_ == "cloud") output_ = Kind::Cloud;
        if (role_ == "radar") output_ = Kind::RadarResult;
        if (role_ == "fusion") output_ = Kind::Pose;
        if (role_ == "planning") output_ = Kind::Decision;
        if (output_ != Kind::Stress) publish_ = std::make_unique<iox::popo::UntypedPublisher>(topic(session, output_));
        delay_ = args.number("delay-ms", 0, 0, 10000) * 1000000;
    }
    void consume(const Header& h)
    {
        if (delay_) waitUntil(ns() + delay_);
        if (role_ == "record")
        {
            const uint32_t sum = fingerprint(bytes(h), h.bytes);
            record_.write(reinterpret_cast<const char*>(&h), sizeof(h));
            record_.write(reinterpret_cast<const char*>(bytes(h)), h.bytes);
            record_.write(reinterpret_cast<const char*>(&sum), sizeof(sum));
            if (!record_) throw std::runtime_error("record write failed");
        }
        if (role_ == "vision") result(h, vision(h));
        if (role_ == "cloud") result(h, cloud(h));
        if (role_ == "radar") result(h, radar(h));
        if (role_ == "fusion") fuse(h);
        if (role_ == "planning") plan(h);
    }
  private:
    void result(const Header& h, const Result& r)
    {
        trace_.event("result", output_, h.sequence, sizeof(r), r.count, nullptr, r.a);
        emit(*publish_, output_, h, r, trace_);
    }
    void fuse(const Header& h)
    {
        if (h.stream == Kind::RadarResult)
        {
            nearestRadarUs_ = h.utcUs;
            return;
        }
        auto pose = unpack<Vehicle>(h);
        if (lastUs_ && h.utcUs > lastUs_ && h.utcUs - lastUs_ < 500000)
        {
            const double dt = (h.utcUs - lastUs_) / 1e6;
            const double predictedX = last_.x + pose.speed * std::cos(pose.yaw) * dt;
            const double predictedY = last_.y + pose.speed * std::sin(pose.yaw) * dt;
            // Weighted blend of the previous kinematic estimate and the dataset pose.
            pose.x = 0.2 * predictedX + 0.8 * pose.x;
            pose.y = 0.2 * predictedY + 0.8 * pose.y;
        }
        last_ = pose;
        lastUs_ = h.utcUs;
        trace_.event("result", output_, h.sequence, sizeof(pose),
                     nearestRadarUs_ && h.utcUs >= nearestRadarUs_ && h.utcUs - nearestRadarUs_ < 500000, nullptr, pose.speed);
        emit(*publish_, output_, h, pose, trace_);
    }
    void plan(const Header& h)
    {
        if (h.stream == Kind::Cloud) { lastCloud_ = unpack<Result>(h); cloudUs_ = h.utcUs; return; }
        if (h.stream == Kind::Vision) { visionUs_ = h.utcUs; return; }
        const auto pose = unpack<Vehicle>(h);
        const auto current = [&](uint64_t time) {
            return time != 0 && (time > h.utcUs ? time - h.utcUs : h.utcUs - time) < 500000;
        };
        const auto ready = current(cloudUs_) && current(visionUs_);
        const auto close = lastCloud_.a > 0 && lastCloud_.a < 5 + pose.speed;
        result(h, {ready ? close ? 2U : 1U : 0U, lastCloud_.a, pose.speed, 0});
    }
    std::string role_;
    Trace& trace_;
    Kind output_ = Kind::Stress;
    std::unique_ptr<iox::popo::UntypedPublisher> publish_;
    std::ofstream record_;
    uint64_t delay_ = 0;
    uint64_t nearestRadarUs_ = 0, lastUs_ = 0, cloudUs_ = 0, visionUs_ = 0;
    Vehicle last_{};
    Result lastCloud_{};
};

void consume(const Options& args, const std::string& session, Trace& log, const std::string& role)
{
    std::vector<Kind> streams;
    if (role == "vision") streams = {Kind::Camera};
    else if (role == "cloud") streams = {Kind::Lidar};
    else if (role == "radar") streams = {Kind::Radar};
    else if (role == "fusion") streams = {Kind::State, Kind::RadarResult};
    else if (role == "planning") streams = {Kind::Vision, Kind::Cloud, Kind::Pose};
    else if (role == "record") streams = {Kind::Camera, Kind::Lidar, Kind::Radar, Kind::State};
    else if (role == "monitor") streams = {Kind::Camera, Kind::Lidar, Kind::Radar, Kind::State, Kind::Decision};
    else if (role == "slow") streams = {kind(args.get("stream", "lidar"))};
    else throw std::runtime_error("unknown consumer role " + role);
    Logic logic(role, log, args, session);
    std::vector<std::unique_ptr<iox::popo::UntypedSubscriber>> subscribers;
    for (const auto stream : streams)
        subscribers.emplace_back(new iox::popo::UntypedSubscriber(topic(session, stream), subscribeOptions(args)));
    iox::popo::WaitSet<> wait;
    for (const auto& sub : subscribers)
        if (wait.attachState(*sub, iox::popo::SubscriberState::HAS_DATA).has_error())
            throw std::runtime_error("cannot attach subscriber");
    std::vector<bool> connected(streams.size(), false);
    bool ready = false;
    while (running())
    {
        if (!ready)
        {
            ready = true;
            for (size_t i = 0; i < streams.size(); ++i)
            {
                if (subscribers[i]->getSubscriptionState() == iox::SubscribeState::SUBSCRIBED && !connected[i])
                {
                    connected[i] = true;
                    log.event("connected", streams[i], 0, 0);
                }
                ready = ready && connected[i];
            }
            if (ready) std::cout << "READY " << role << std::endl;
        }
        const auto events = wait.timedWait(iox::units::Duration::fromMilliseconds(50));
        for (size_t i = 0; i < streams.size(); ++i)
        {
            auto& sub = *subscribers[i];
            if (sub.hasMissedData()) log.event("overflow_observed", streams[i], 0, 0);
            for (const auto* event : events)
            {
                if (!event->doesOriginateFrom(&sub)) continue;
                auto sample = sub.take();
                if (sample.has_error()) continue;
                uint64_t seq = 0;
                uint32_t length = 0;
                {
                    Received hold(sub, sample.value());
                    const auto& head = hold.header();
                    seq = head.sequence;
                    length = head.bytes;
                    const auto at = ns();
                    log.event("take", head.stream, seq, length, at >= head.sentNs ? at - head.sentNs : 0, hold.raw());
                    logic.consume(head);
                }
                log.event("release", streams[i], seq, length);
            }
        }
    }
}

void reserve(const Options& args, const std::string& session, Trace& log)
{
    const auto size = args.number("bytes", 12 * 1024 * 1024, 1, MAX_BYTES);
    iox::popo::UntypedPublisher publisher(topic(session, Kind::Stress));
    std::vector<std::unique_ptr<Loan>> held;
    bool failed = false;
    for (uint64_t i = 0; i < 16; ++i)
    {
        auto next = std::make_unique<Loan>(publisher, size);
        if (!next->data())
        {
            log.event("loan_failed", Kind::Stress, i + 1, size);
            failed = true;
            break;
        }
        log.event("loan", Kind::Stress, i + 1, size, 0, next->data());
        held.push_back(std::move(next));
    }
    waitUntil(ns() + 1600000000);
    held.clear();
    log.event("release_held", Kind::Stress, 0, size);
    Loan recovered(publisher, size);
    if (!recovered.data() || !failed) throw std::runtime_error("pressure test did not demonstrate failure and recovery");
    log.event("recovered", Kind::Stress, 0, size, 0, recovered.data());
}
}
int inspect(const drive::Options&);
int main(int argc, char** argv)
{
    try
    {
        if (argc < 2 || std::string(argv[1]) == "--help")
        {
            std::cout << "driveipc publish|consume|stress|reserve|inspect [--session id --trace file ...]\n";
            return argc < 2 ? 2 : 0;
        }
        const Options args(argc, argv);
        const std::string mode(argv[1]);
        const auto role = args.get("role", "monitor");
        init(args.get("name", mode == "consume" ? role : mode + "-" + args.get("stream", "")));
        if (mode == "inspect") return inspect(args);
        Trace trace(args.get("trace"), args.get("name", mode == "consume" ? role : mode));
        const auto session = args.get("session", "demo");
        if (mode == "publish" || mode == "stress") publisher(args, session, trace, mode == "stress");
        else if (mode == "consume") consume(args, session, trace, role);
        else if (mode == "reserve") reserve(args, session, trace);
        else throw std::runtime_error("unknown mode");
        return 0;
    }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
