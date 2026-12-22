#include "drive/core.hpp"
#include "drive/fusion.hpp"
#include "drive/processing.hpp"
#include "drive/prefetch.hpp"
#include "drive/replay.hpp"
#include "drive/scene.hpp"
#include "iceoryx_posh/popo/wait_set.hpp"
#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <sys/resource.h>
#include <type_traits>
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

void waitReplay(const std::string& clock,uint64_t mediaUs,uint64_t start,double speed)
{
    if (clock.empty())
    {
        waitUntil(start+static_cast<uint64_t>(mediaUs*1000/speed));
        return;
    }
    while (running())
    {
        uint64_t anchor=0,origin=0,rate=0;
        bool paused=false;
        if (!(std::ifstream(clock) >> anchor >> origin >> rate >> paused) || rate<100 || rate>4000)
            throw std::runtime_error("invalid shared replay clock");
        const auto now=ns();
        if (paused)
        {
            waitUntil(now+15000000);
            continue;
        }
        const auto deadline=anchor+(mediaUs>origin ? (mediaUs-origin)*1000000/rate : 0);
        if (now>=deadline) return;
        waitUntil(std::min(deadline,now+uint64_t{10000000}));
    }
}

void fillHeader(Header& h, Kind stream, uint64_t seq, uint64_t utc)
{
    h.stream = stream;
    h.sequence = seq;
    h.utcUs = utc;
    h.sentNs = ns();
}

void emitEnd(iox::popo::UntypedPublisher& publisher, Kind stream, uint64_t sequence, uint64_t stamp, Trace& trace)
{
    Loan packet(publisher,0);
    if (!packet.data()) throw std::runtime_error(std::string("could not publish end marker for ") + name(stream));
    auto& header = *packet.data();
    header.reserved = END_OF_STREAM;
    fillHeader(header,stream,sequence,stamp);
    trace.event("end",stream,sequence,0);
    packet.publish();
}

// Capture only the metadata while the loan is owned. No log I/O between
// timestamp and publish(), and no dereference of the Chunk after transfer.
void deliver(Loan& loan,Trace& trace,uint64_t sourceUs,bool result)
{
    auto& h=*loan.data();
    const ChunkStamp stamp(&h);
    const auto crc=fingerprint(bytes(h),h.bytes);
    if (result) trace.event("algorithm_crc",h.stream,h.sequence,h.bytes,crc,nullptr,0,h.utcUs);
    h.sentNs=ns();
    const Header copy=h;
    loan.publish();
    const auto done=ns();
    trace.message("publish",copy,stamp,crc,copy.sentNs,copy.sentNs);
    auto original=copy;
    original.utcUs=sourceUs;
    trace.message("publish_done",original,stamp,crc,done,done-copy.sentNs);
}

void publisher(const Options& args, const std::string& session, Trace& log, bool stress)
{
    const auto stream = kind(args.get("stream", "stress"));
    const bool block=args.get("qos")=="block";
    iox::popo::UntypedPublisher publisher(topic(session, stream), publishOptions(block));
    std::unique_ptr<Dataset> dataset;
    std::vector<Event> frames;
    uint64_t origin=0,end=0,period=0;
    if (stress)
    {
        const auto hz = args.number("hz", 50, 1, 10000);
        const auto count = args.number("count", 400, 1, 500000);
        const auto length = args.number("bytes", 1024 * 1024, 1, MAX_BYTES);
        for (uint64_t i = 0; i < count; ++i) frames.push_back({i * 1000000 / hz, stream, {}, static_cast<uint32_t>(length)});
        period=frames.back().stamp+200000;
    }
    else
    {
        dataset = openSource(args.get("manifest"),args.get("capture"));
        const auto duration = args.number("duration",0,0,86400)*1000000;
        const ReplayRange range(dataset->events(),args.number("offset-us",0,0,86400000000ULL),duration);
        origin=range.origin;
        end=range.end;
        period=range.period();
        uint64_t ordinal=0;
        for (const auto& frame : dataset->events())
        {
            if (frame.stream!=stream) continue;
            ++ordinal;
            if (!range.contains(frame.stamp)) continue;
            frames.push_back(frame);
            if (!frame.sequence) frames.back().sequence=ordinal;
        }
    }
    const auto prefetch = args.get("prefetch","off");
    if (prefetch != "off" && prefetch != "on") throw std::runtime_error("expected --prefetch off|on");
    std::cout << "READY " << name(stream) << std::endl;
    const auto start = gate(args.get("gate"));
    const auto clock=args.get("clock");
    const auto loops = args.number("loops", 1, 1, 50);
    const auto repeat=dataset && args.number("repeat",0,0,1);
    const auto speed = args.real("speed",1,0.1,4);
    uint64_t seq = args.number("seq-base", 0, 0, 100000000);
    uint64_t stamp = origin;
    for (uint64_t loop = 0; (loop < loops || repeat) && running(); ++loop)
    {
        std::unique_ptr<Prefetch> reader;
        if (dataset && stream == Kind::Lidar && prefetch == "on" && !frames.empty())
            reader = std::make_unique<Prefetch>(*dataset,frames);
        const auto base = seq;
        if (frames.empty()) waitReplay(clock,loop*period+end-origin,start,speed);
        for (const auto& f : frames)
        {
            if (!running()) break;
            waitReplay(clock,loop*period+f.stamp-origin,start,speed);
            if (!running()) break;
            if (f.sequence > std::numeric_limits<uint64_t>::max()-base || (!f.sequence && seq == std::numeric_limits<uint64_t>::max()))
                throw std::runtime_error("replay sequence overflow");
            seq = f.sequence ? base+f.sequence : seq+1;
            stamp = f.stamp+loop*period;
            // WAIT_FOR_CONSUMER applies at publish, but several streams can exhaust
            // their common size class before publish. Bound this separate wait.
            Loan packet(publisher,f.size,dataset && block ? 500000000ULL : 0);
            if (packet.waitNs()) log.event("loan_wait_ns",stream,seq,f.size,packet.waitNs());
            auto* head = packet.data();
            if (!head)
            {
                if (reader) reader->pop(nullptr);
                log.event("loan_failed", stream, seq, f.size);
                continue;
            }
            log.event("loan", stream, seq, f.size, 0, head);
            auto* target = bytes(*head);
            if (dataset)
            {
                const auto before=ns();
                uint64_t readNs = 0;
                if (reader) readNs = reader->pop(target);
                else dataset->read(f,target);
                const auto blocked = ns()-before;
                log.event("read_ns",stream,seq,f.size,reader ? readNs : blocked);
                if (stream == Kind::Lidar) log.event("read_block_ns",stream,seq,f.size,blocked);
            }
            else std::memset(target, static_cast<int>(seq & 255), f.size);
            head->reserved = f.format;
            fillHeader(*head, stream, seq, stress ? 0 : stamp);
            deliver(packet,log,f.stamp,false);
        }
    }
    struct rusage usage{};
    if (dataset && stream == Kind::Lidar && getrusage(RUSAGE_SELF,&usage) == 0)
        log.event("peak_rss_kib",stream,seq,0,usage.ru_maxrss);
    if (dataset && running()) emitEnd(publisher,stream,seq,stamp,log);
}

template<class T>
T unpack(const Header& h, bool allowDetail = false)
{
    if (h.bytes < sizeof(T) || (!allowDetail && h.bytes != sizeof(T))) throw std::runtime_error("unexpected typed body size");
    T value{};
    std::memcpy(&value, bytes(h), sizeof(T));
    return value;
}

template<class T, class Element = unsigned char>
void emit(iox::popo::UntypedPublisher& publisher, Kind stream, const Header& input, const T& result, Trace& log,
          const std::vector<Element>& detail = {}, uint32_t format = 0)
{
    static_assert(std::is_trivially_copyable<T>::value && std::is_trivially_copyable<Element>::value,
                  "IPC results must be byte-copyable");
    static_assert(sizeof(T) <= MAX_BYTES, "result header exceeds the payload limit");
    if (detail.size() > (MAX_BYTES - sizeof(T)) / sizeof(Element))
        throw std::runtime_error("result too large for IPC payload");
    const auto detailBytes = detail.size() * sizeof(Element);
    const auto size = sizeof(T) + detailBytes;
    Loan loan(publisher, static_cast<uint32_t>(size));
    if (!loan.data())
    {
        log.event("loan_failed", stream, input.sequence, static_cast<uint32_t>(size));
        return;
    }
    auto& header = *loan.data();
    log.event("loan",stream,input.sequence,size,0,&header);
    auto* target = bytes(header);
    std::memcpy(target, &result, sizeof(T));
    if (detailBytes) std::memcpy(target + sizeof(T), detail.data(), detailBytes);
    header.reserved = format;
    fillHeader(header, stream, input.sequence, input.utcUs);
    deliver(loan,log,input.utcUs,true);
}

std::string calibration(const Options& args)
{
    const auto file = args.get("calibration");
    if (!file.empty())
    {
        const auto text = readCalibration(file);
        if (text.empty()) throw std::runtime_error("empty or missing calibration override: " + file);
        return text;
    }
    const auto manifest = args.get("manifest"), capture = args.get("capture");
    return manifest.empty() && capture.empty() ? std::string{} : openSource(manifest,capture)->calibration();
}

class Logic
{
  public:
    Logic(std::string role, Trace& trace, const Options& args, const std::string& session)
        : role_(std::move(role)), trace_(trace)
    {
        if (role_ == "record") record_ = std::make_unique<CaptureWriter>(args.get("output"),calibration(args));
        if (role_ == "scene") scene_ = std::make_unique<SceneSink>(args.get("output"));
        if (role_ == "vision")
        {
            output_ = Kind::Vision;
            vision_ = std::make_unique<VisionDetector>(args.get("model"),args.number("vision-threads",2,1,8),
                                                       args.real("confidence",0.35,0.05,0.95));
        }
        if (role_ == "vehicle") output_ = Kind::Pose;
        if (role_ == "cloud") output_ = Kind::Cloud;
        if (role_ == "radar")
        {
            output_ = Kind::RadarResult;
            radar_ = RadarCalibration(calibration(args));
        }
        const auto options = publishOptions(args.get("qos") == "block");
        if (role_ == "fusion")
        {
            output_ = Kind::Tracks;
            const auto sync=args.get("sync","strict");
            std::unique_ptr<Dataset> source;
            if (sync=="indexed") source=openSource(args.get("manifest"),args.get("capture"));
            const auto calib=source && args.get("calibration").empty() ? source->calibration() : calibration(args);
            fusion_ = std::make_unique<Fusion>(calib,sync,source.get(),args.number("offset-us",0,0,86400000000ULL),
                                               args.number("duration",0,0,86400)*1000000);
        }
        if (role_ == "planning") output_ = Kind::Decision;
        if (output_ != Kind::Stress)
            publish_ = std::make_unique<iox::popo::UntypedPublisher>(topic(session,output_),options);
        delay_ = args.number("delay-ms",0,0,10000)*1000000;
    }

    void consume(const Header& h)
    {
        if (delay_) waitUntil(ns()+delay_);
        if (record_) record_->append(h);
        if (vision_) processed(h,vision_->process(h));
        if (role_ == "cloud") processed(h,cloudResult(h));
        if (role_ == "radar") processed(h,radarResult(h,radar_));
        if (scene_) scene_->accept(h);
        if (role_ == "vehicle")
        {
            const auto pose=unpack<Vehicle>(h);
            if (!validPose(pose) || !h.utcUs || h.utcUs<=previousUs_)
                throw std::runtime_error("invalid or unordered vehicle state");
            // Do not draw a jump across a seek, loop boundary or sampling gap.
            const auto dt=h.utcUs-previousUs_;
            Motion sample{pose,0,0,0};
            if (previousUs_ && dt<=100000)
            {
                sample.distance=previous_.distance+std::hypot(pose.x-previous_.pose.x,pose.y-previous_.pose.y);
                sample.deltaUs=dt;
                sample.yawRate=std::remainder(pose.yaw-previous_.pose.yaw,6.283185307179586)*1e6/dt;
            }
            previous_=sample;
            previousUs_=h.utcUs;
            emit(*publish_,Kind::Pose,h,sample,trace_);
        }
        if (fusion_) fuse(&h);
        if (role_ == "planning")
        {
            const auto meta = unpack<TrackMeta>(h,true);
            const auto decision = decide(meta,readTracks(bytes(h),h.bytes,meta));
            trace_.event("result",output_,h.sequence,sizeof(decision),decision.summary.count,nullptr,decision.summary.a);
            emit(*publish_,output_,h,decision,trace_);
        }
    }

    void end(const Header& h) { if (fusion_) fuse(&h); }
    uint64_t waitNs() const { return fusion_ ? fusion_->waitNs() : 50000000; }
    void afterDispatch()
    {
        if (fusion_ && !fusion_->waitNs()) fuse(nullptr);
        if (scene_) scene_->refresh();
    }
    void finish()
    {
        if (scene_) scene_->flush();
        if (record_) record_->finish();
    }
    void drained(const Header& h)
    {
        if (publish_) emitEnd(*publish_,output_,h.sequence,h.utcUs,trace_);
        finish();
        std::cout << "DRAINED " << role_ << std::endl;
    }

  private:
    void processed(const Header& h, const Processed& r)
    {
        const auto size = static_cast<uint32_t>(sizeof(Result)+r.detail.size());
        trace_.event("result",output_,h.sequence,size,r.summary.count,nullptr,r.summary.a);
        if (r.inferenceNs)
        {
            trace_.event("inference_ns",output_,h.sequence,size,r.inferenceNs);
            trace_.event("inference_start_ns",output_,h.sequence,size,r.inferenceStartNs);
        }
        emit(*publish_,output_,h,r.summary,trace_,r.detail,r.format);
    }

    void fuse(const Header* h)
    {
        const auto publish = [this](const FusionFrame& frame) {
            const auto size = sizeof(TrackMeta) + frame.tracks.size() * sizeof(Track);
            trace_.event("result",Kind::Tracks,frame.source.sequence,static_cast<uint32_t>(size),
                         frame.tracks.size(),nullptr,frame.meta.flags);
            for (const auto flag : {TRACK_CAMERA,TRACK_RADAR,TRACK_CONFIRMED})
            {
                const auto count = std::count_if(frame.tracks.begin(),frame.tracks.end(),[flag](const Track& t) { return t.flags & flag; });
                trace_.event(flag == TRACK_CAMERA ? "camera_associated" : flag == TRACK_RADAR ? "radar_associated" : "confirmed",
                             Kind::Tracks,frame.source.sequence,0,count);
            }
            emit(*publish_,Kind::Tracks,frame.source,frame.meta,trace_,frame.tracks,TRACKS_FORMAT);
            const auto seq = frame.source.sequence;
            trace_.event("combine_start_ns",Kind::Tracks,seq,0,frame.combineStartNs);
            trace_.event("combine_ns",Kind::Tracks,seq,0,frame.combineNs);
            if (frame.meta.flags & SYNC_RADAR)
            {
                const auto delta = int64_t(frame.source.utcUs) - int64_t(frame.meta.radarUs);
                trace_.event("radar_age_ms",Kind::Tracks,seq,0,frame.meta.flags,nullptr,delta/1000.,frame.meta.radarUs);
            }
        };
        if (h) fusion_->accept(*h,publish);
        else fusion_->expire(publish);
    }

    std::string role_;
    Trace& trace_;
    Kind output_ = Kind::Stress;
    std::unique_ptr<iox::popo::UntypedPublisher> publish_;
    Motion previous_{};
    uint64_t previousUs_=0;
    std::unique_ptr<CaptureWriter> record_;
    std::unique_ptr<SceneSink> scene_;
    std::unique_ptr<VisionDetector> vision_;
    std::unique_ptr<Fusion> fusion_;
    RadarCalibration radar_;
    uint64_t delay_ = 0;
};

void consume(const Options& args, const std::string& session, Trace& log, const std::string& role)
{
    std::vector<Kind> streams;
    if (role == "vision") streams = {Kind::Camera};
    else if (role == "cloud") streams = {Kind::Lidar};
    else if (role == "radar") streams = {Kind::Radar};
    else if (role == "vehicle") streams = {Kind::State};
    else if (role == "fusion") streams = {Kind::Pose, Kind::Cloud, Kind::RadarResult, Kind::Vision};
    else if (role == "planning") streams = {Kind::Tracks};
    else if (role == "record") streams = {Kind::Camera, Kind::Lidar, Kind::Radar, Kind::State};
    else if (role == "monitor") streams = {Kind::Camera, Kind::Lidar, Kind::Radar, Kind::State, Kind::Decision};
    else if (role == "scene") streams = {Kind::Vision, Kind::Cloud, Kind::RadarResult, Kind::Pose, Kind::Tracks, Kind::Decision};
    else if (role == "slow") streams = {kind(args.get("stream", "lidar"))};
    else throw std::runtime_error("unknown consumer role " + role);
    // Only the single-input rule consumer drains bursts. Keep multi-input
    // dispatch round-robin and preserve the deliberate delay of slow readers.
    const auto batch = role=="planning" ? args.number("batch",8,1,8) : 1;
    Logic logic(role, log, args, session);
    std::vector<std::unique_ptr<iox::popo::UntypedSubscriber>> subscribers;
    for (const auto stream : streams)
    {
        auto options=subscribeOptions(args);
        if (role=="record" && stream==Kind::State)
            options.queueCapacity=args.number("state-queue",options.queueCapacity,1,64);
        if (stream==Kind::Pose || (stream==Kind::State && role!="record"))
            options.queueCapacity=std::max<uint64_t>(options.queueCapacity,32);
        subscribers.emplace_back(new iox::popo::UntypedSubscriber(topic(session,stream),options));
    }
    iox::popo::WaitSet<> wait;
    for (const auto& sub : subscribers)
        if (wait.attachState(*sub, iox::popo::SubscriberState::HAS_DATA).has_error())
            throw std::runtime_error("cannot attach subscriber");
    std::vector<bool> connected(streams.size(), false), ended(streams.size(), false);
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
        const auto events = wait.timedWait(iox::units::Duration::fromNanoseconds(logic.waitNs()));
        for (size_t i = 0; i < streams.size(); ++i)
        {
            auto& sub = *subscribers[i];
            if (sub.hasMissedData()) log.event("overflow_observed", streams[i], 0, 0);
            for (const auto* event : events)
            {
                if (!event->doesOriginateFrom(&sub)) continue;
                for (uint64_t n=0; n<batch && running() && (n==0 || sub.hasData()); ++n)
                {
                    auto sample = sub.take();
                    if (sample.has_error()) break;
                    const auto at=ns();
                    Header copy{};
                    const ChunkStamp stamp(sample.value());
                    uint32_t crc=0;
                    uint64_t processing=0;
                    {
                        Received hold(sub, sample.value());
                        const auto& head = hold.header();
                        if (head.stream != streams[i] || ended[i]) throw std::runtime_error("unexpected input stream state");
                        if (isEnd(head))
                        {
                            log.event("end_take",head.stream,head.sequence,0);
                            logic.end(head);
                            ended[i] = true;
                            if (std::all_of(ended.begin(),ended.end(),[](bool done) { return done; })) logic.drained(head);
                            break;
                        }
                        copy=head;
                        crc=fingerprint(bytes(head),head.bytes);
                        log.message("take",copy,stamp,crc,at,at>=copy.sentNs ? at-copy.sentNs : 0);
                        const auto begin=ns();
                        logic.consume(head);
                        processing=ns()-begin;
                    }
                    // The handle has now released the sample. Only use the local metadata.
                    log.message("release",copy,stamp,crc,ns(),processing);
                }
            }
        }
        logic.afterDispatch();
    }
    logic.finish();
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

void sourceInfo(const Options& args)
{
    const auto source = openSource(args.get("manifest"),args.get("capture"));
    std::array<size_t,4> counts{};
    std::vector<uint32_t> lidar;
    size_t total = 0;
    bool lidarClosed = false;
    const auto verify = args.number("verify",0,0,1);
    std::vector<unsigned char> buffer;
    if (verify) buffer.resize(MAX_BYTES);
    for (const auto& event : source->events())
    {
        ++counts[static_cast<size_t>(event.stream)];
        if (verify) source->read(event,buffer.data());
        if (event.stream == Kind::Lidar && !lidarClosed)
        {
            lidarClosed = lidar.size() == 64 || total+event.size > 96*1024*1024;
            if (!lidarClosed) { total += event.size; lidar.push_back(event.size); }
        }
    }
    std::cout << "{\"first_us\":" << source->events().front().stamp << ",\"last_us\":" << source->events().back().stamp
              << ",\"calibrated\":" << (source->calibration().empty() ? "false" : "true")
              << ",\"counts\":{\"camera\":" << counts[0] << ",\"lidar\":" << counts[1] << ",\"radar\":" << counts[2]
              << ",\"state\":" << counts[3] << "},\"lidar_workload_sizes\":[";
    for (size_t i = 0; i < lidar.size(); ++i) std::cout << (i == 0 ? "" : ",") << lidar[i];
    std::cout << "]}\n";
}
}
int inspect(const drive::Options&);
int main(int argc, char** argv)
{
    try
    {
        if (argc < 2 || std::string(argv[1]) == "--help")
        {
            std::cout << "driveipc publish|consume|stress|reserve|inspect|source-info [--manifest FILE|--capture FILE]"
                         " [--sync strict|indexed|adaptive] [--batch 1..8] [--prefetch on|off (lidar)]\n";
            return argc < 2 ? 2 : 0;
        }
        const Options args(argc, argv);
        const std::string mode(argv[1]);
        if (mode == "source-info") { sourceInfo(args); return 0; }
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
