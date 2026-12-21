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
        std::ofstream(list) << "20 lidar ../sensor\n";
        bool rejected=false;
        try { drive::openManifest(list); } catch (const std::runtime_error&) { rejected=true; }
        test(rejected,"manifest path rejection");
        std::remove(payload.c_str()); std::remove(list.c_str()); ::rmdir(root.c_str());
        return 0;
    }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
