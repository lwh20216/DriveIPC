#include "drive/core.hpp"
#include "drive/fusion.hpp"
#include "drive/prefetch.hpp"
#include <chrono>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

namespace
{
void test(bool ok, const char* detail)
{
    if (!ok) throw std::runtime_error(detail);
}

void checkReplayIndex(const std::string& manifest)
{
    using namespace drive;
    // Tie at 150 ms goes to the earlier radar. The last radar is excluded
    // by the exclusive end of the selected range.
    std::ofstream(manifest) << "100000 radar sensor\n150000 lidar sensor\n175000 lidar sensor\n"
                            << "200000 radar sensor\n290000 lidar sensor\n300000 radar sensor\n";
    auto source=openManifest(manifest);
    Fusion indexed("","indexed",source.get(),0,200000);
    std::vector<TrackMeta> results;
    const auto collect=[&](const FusionFrame& frame) { results.push_back(frame.meta); };
    struct Packet { Header header; Result summary; CloudMeta cloud; };
    const auto send=[&](Kind kind,uint64_t stamp) {
        const bool lidar=kind==Kind::Cloud;
        Packet packet{{MAGIC,kind,1,stamp,0,uint32_t(sizeof(Result)+(lidar ? sizeof(CloudMeta) : 0)),
                      lidar ? CLOUD_FORMAT : RADAR_POWER_MAGIC},{},{}};
        indexed.accept(packet.header,collect);
    };
    indexed.accept({MAGIC,Kind::Pose,0,0,0,0,END_OF_STREAM},collect);
    send(Kind::Cloud,150000);
    test(results.empty(),"index cannot invent a pending sample");
    send(Kind::RadarResult,100000);
    test(results.size()==1 && results.back().radarUs==100000,"early nearest match on tie");
    send(Kind::Cloud,175000);
    test(results.size()==1,"wait for closer future sample");
    send(Kind::RadarResult,200000);
    send(Kind::Cloud,290000);
    test(results.size()==3 && results[1].radarUs==200000 && !results[2].radarUs,"exclusive end, no match");
    send(Kind::RadarResult,1050000);
    send(Kind::Cloud,1100000);
    test(results.size()==4 && results.back().radarUs==1050000,"loop remaps the selected timestamps");

    Fusion seek("","indexed",source.get(),50000,0);
    seek.accept({MAGIC,Kind::Pose,0,0,0,0,END_OF_STREAM},collect);
    Packet packet{{MAGIC,Kind::Cloud,1,150000,0,sizeof(Result)+sizeof(CloudMeta),CLOUD_FORMAT},{},{}};
    seek.accept(packet.header,collect);
    test(results.size()==4,"seek waits for first eligible radar");
    packet.header={MAGIC,Kind::RadarResult,1,200000,0,sizeof(Result),RADAR_POWER_MAGIC};
    seek.accept(packet.header,collect);
    test(results.size()==5 && results.back().radarUs==200000,"discard pre-seek candidate");
}

void checkFusion()
{
    using namespace drive;
    struct CloudPacket { Header header; Result summary; CloudMeta meta; };
    struct RadarPacket { Header header; Result summary; };
    const RadarPacket radar{{MAGIC,Kind::RadarResult,1,100000,0,sizeof(Result),RADAR_POWER_MAGIC},{}};
    CloudPacket cloud{{MAGIC,Kind::Cloud,1,155000,0,sizeof(Result)+sizeof(CloudMeta),CLOUD_FORMAT},{},{}};
    bool rejected = false;
    try { Fusion invalid("","unknown"); } catch (const std::runtime_error&) { rejected = true; }
    test(rejected,"invalid sync policy");
    Fusion strict(""), adaptive("","adaptive");
    std::vector<TrackMeta> output;
    const auto collect = [&](const FusionFrame& f) { output.push_back(f.meta); };
    for (auto* fusion : {&strict,&adaptive})
    {
        fusion->accept(radar.header,collect);
        fusion->accept(cloud.header,collect);
    }
    ++cloud.header.utcUs;
    ++cloud.header.sequence;
    adaptive.accept(cloud.header,collect);
    test(output.empty(),"no premature timeout");
    std::this_thread::sleep_for(std::chrono::milliseconds(140));
    strict.expire(collect);
    test(output.empty(),"strict still waits for watermarks");
    adaptive.expire(collect);
    test(output.size()==2,"adaptive timeout without more events");
    constexpr auto fallback = SYNC_RADAR | SYNC_RADAR_REUSED | SYNC_DEGRADED | SYNC_DEADLINE;
    test((output[0].flags & fallback)==fallback && output[0].radarUs==100000,"55 ms radar fallback");
    test(!(output[1].flags & (SYNC_RADAR | SYNC_RADAR_REUSED)) && !output[1].radarUs
         && (output[1].flags & SYNC_DEGRADED),"expired radar excluded");
    for (auto kind : {Kind::Vision,Kind::Pose,Kind::RadarResult})
        strict.accept({MAGIC,kind,0,0,0,0,END_OF_STREAM},collect);
    test(output.size()==3 && output.back().flags==SYNC_RADAR,"strict EOS unchanged");
}
}
int main()
{
    try
    {
        checkFusion();
        static_assert(sizeof(drive::Header)==40, "recording header ABI");
        static_assert(sizeof(drive::Vehicle)==40, "Boreas state ABI");
        test(drive::kind("radar")==drive::Kind::Radar,"topic mapping");
        const char sample[]="123456789";
        test(drive::fingerprint(sample,9)==0xCBF43926U,"CRC32 verification");
        char directory[]="/tmp/drive-unit-XXXXXX";
        test(::mkdtemp(directory)!=nullptr,"temporary directory");
        const auto root=std::string(directory);
        const auto payload=root+"/sensor";
        const auto list=root+"/manifest.tsv";
        {
            std::ofstream(payload) << "123456789";
            std::ofstream(list) << "20 lidar sensor\n10 camera sensor\n";
        }
        auto input=drive::openManifest(list);
        test(input->events()[0].stamp==10 && input->events()[1].size==9,"dataset ordering");
        unsigned char target[9]{};
        input->read(input->events()[1],target);
        test(drive::fingerprint(target,9)==0xCBF43926U,"direct dataset read");
        auto frames=input->events();
        frames[0].size=3;
        frames.push_back(frames[0]);
        frames.push_back(frames[1]);
        frames.back().path=root+"/missing";
        {
            drive::Prefetch reader(*input,frames);
            reader.pop(nullptr);
            std::memset(target,0,sizeof(target));
            reader.pop(target);
            test(!std::memcmp(target,sample,9),"prefetch loan skip and ordering");
            reader.pop(target);
            bool failed=false;
            try { reader.pop(target); } catch (const std::runtime_error&) { failed=true; }
            test(failed,"prefetch error propagation");
        }
        { drive::Prefetch cancelled(*input,frames); }
        checkReplayIndex(list);
        std::ofstream(list) << "20 lidar ../sensor\n";
        bool rejected=false;
        try { drive::openManifest(list); } catch (const std::runtime_error&) { rejected=true; }
        test(rejected,"manifest path rejection");
        std::remove(payload.c_str()); std::remove(list.c_str()); ::rmdir(root.c_str());
        return 0;
    }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
