#include "drive/workload.hpp"

#include <algorithm>
#include <stdexcept>

namespace drive
{
RecordedWorkload recordedWorkload(const std::string& manifest,const std::string& capture,Kind stream)
{
    if (stream>Kind::State)
        throw std::runtime_error("benchmark stream must be camera, lidar, radar or state");
    const auto input=openSource(manifest,capture);
    RecordedWorkload source;
    size_t total=0;
    for (const auto& event : input->events())
    {
        if (event.stream!=stream) continue;
        if (source.frames.size()==64 || total+event.size>96*1024*1024) break;
        if (!source.frames.empty() && event.stamp<=source.frames.back().utc)
            throw std::runtime_error("recorded stream timestamps must increase");
        RecordedFrame frame{event.stamp,0,std::vector<unsigned char>(event.size)};
        input->read(event,frame.payload.data());
        frame.checksum=fingerprint(frame.payload.data(),event.size);
        source.frames.push_back(std::move(frame));
        total+=event.size;
        source.maxBytes=std::max(source.maxBytes,event.size);
    }
    if (source.frames.empty())
        throw std::runtime_error("no recorded benchmark samples for the selected stream");
    std::vector<uint64_t> intervals;
    for (size_t i=1;i<source.frames.size();++i)
        intervals.push_back(source.frames[i].utc-source.frames[i-1].utc);
    if (!intervals.empty())
    {
        const auto middle=intervals.begin()+intervals.size()/2;
        std::nth_element(intervals.begin(),middle,intervals.end());
        source.period=(source.frames.back().utc-source.frames.front().utc+*middle)*1000;
    }
    return source;
}
} // namespace drive
