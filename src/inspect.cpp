#include "drive/core.hpp"
#include "iceoryx_posh/popo/listener.hpp"
#include "iceoryx_posh/popo/subscriber.hpp"
#include "iceoryx_posh/roudi/introspection_types.hpp"
#include "iceoryx_posh/runtime/service_discovery.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <sys/statvfs.h>
#include <unistd.h>

namespace
{
using namespace iox::roudi;
using namespace drive;
using Processes = iox::popo::Subscriber<ProcessIntrospectionFieldTopic>;

iox::popo::SubscriberOptions latest()
{
    iox::popo::SubscriberOptions opts;
    opts.queueCapacity = 1;
    opts.historyRequest = 1;
    return opts;
}

template<class Write>
void snapshot(const std::string& file, Write write)
{
    const auto temp = file + ".partial";
    std::ofstream output(temp);
    write(output);
    output.close();
    if (!output || std::rename(temp.c_str(), file.c_str()) != 0)
        throw std::runtime_error("cannot write snapshot " + file);
}

struct Cpu
{
    uint64_t ticks = 0;
    uint64_t time = 0;
};
struct ProcessState
{
    std::map<int, Cpu> cpu;
    std::atomic<uint64_t> notifications{0};
    std::vector<std::pair<int, std::string>> current;
    std::mutex mutex;
};

void received(Processes* reader, ProcessState* state)
{
    reader->take().and_then([&](auto& data) {
        std::lock_guard<std::mutex> guard(state->mutex);
        state->current.clear();
        for (const auto& row : data->m_processList)
            state->current.emplace_back(row.m_pid, row.m_name.c_str());
        state->notifications.fetch_add(1, std::memory_order_relaxed);
    });
}

void procStats(std::ostream& out, std::ostream& map, int pid, const std::string& title,
               ProcessState& state)
{
    const auto directory = "/proc/" + std::to_string(pid);
    std::string line;
    if (!std::getline(std::ifstream(directory + "/stat"), line))
        return;
    const auto right = line.rfind(')');
    if (right == std::string::npos) return;
    std::istringstream stat(line.substr(right + 2));
    std::vector<std::string> fields{std::istream_iterator<std::string>(stat), {}};
    if (fields.size() < 18) return;
    const auto total = std::stoull(fields[11]) + std::stoull(fields[12]);
    const auto now = ns();
    auto& previous = state.cpu[pid];
    double cpu = -1;
    if (previous.time && total >= previous.ticks && now > previous.time)
        cpu = (total - previous.ticks) * 1e11 / (sysconf(_SC_CLK_TCK) * double(now - previous.time));
    previous = {total, now};
    auto memory = [&](const char* file, const char* key) -> long {
        std::ifstream input(directory + '/' + file);
        std::string row;
        while (std::getline(input, row))
            if (row.find(key) == 0) { long value = -1; std::istringstream(row.substr(std::strlen(key))) >> value; return value; }
        return -1;
    };
    out << pid << '\t' << title << '\t' << fields[0] << '\t' << fields[17] << '\t' << cpu << '\t'
        << memory("status", "VmRSS:") << '\t' << memory("smaps_rollup", "Pss:") << '\n';
    std::ifstream maps(directory + "/maps");
    while (std::getline(maps, line))
        if (line.find("/dev/shm/") != std::string::npos) map << pid << '\t' << line << '\n';
}
}

int inspect(const drive::Options& args)
{
    const auto path = args.get("output", ".");
    const auto session = args.get("session", "demo");
    ProcessState context;
    Processes processes(IntrospectionProcessService, latest());
    iox::popo::Listener listener;
    if (listener.attachEvent(processes, iox::popo::SubscriberEvent::DATA_RECEIVED,
        iox::popo::createNotificationCallback(received, context)).has_error())
        throw std::runtime_error("cannot attach introspection Listener");

    iox::popo::Subscriber<MemPoolIntrospectionInfoContainer> pools(IntrospectionMempoolService, latest());
    iox::popo::Subscriber<PortIntrospectionFieldTopic> ports(IntrospectionPortService, latest());
    iox::popo::Subscriber<SubscriberPortChangingIntrospectionFieldTopic> queues(
        IntrospectionSubscriberPortChangingDataService, latest());
    iox::popo::Subscriber<PortThroughputIntrospectionFieldTopic> throughput(IntrospectionPortThroughputService, latest());
    iox::runtime::ServiceDiscovery discovery;
    while (running())
    {
        pools.take().and_then([&](auto& data) {
            snapshot(path + "/pools.tsv", [&](auto& out) {
                out << "snapshot_ns\tgroup_index\tchunk_bytes\tused\ttotal\tmin_free\n";
                for (const auto& segment : *data)
                    for (const auto& pool : segment.m_mempoolInfo)
                        out << ns() << '\t' << segment.m_id << '\t' << pool.m_chunkSize << '\t'
                            << pool.m_usedChunks << '\t' << pool.m_numChunks << '\t' << pool.m_minFreeChunks << '\n';
            });
        });
        ports.take().and_then([&](auto& data) {
            snapshot(path + "/ports.tsv", [&](auto& out) {
                out << "direction\tindex_or_id\truntime\tinstance\tstream\n";
                for (const auto& port : data->m_publisherList)
                    if (port.m_caproServiceID == iox::capro::IdString_t{"DriveIPC"})
                        out << "PUB\t" << port.m_publisherPortID << '\t' << port.m_name.c_str() << '\t'
                            << port.m_caproInstanceID.c_str() << '\t' << port.m_caproEventMethodID.c_str() << '\n';
                for (uint64_t i = 0; i < data->m_subscriberList.size(); ++i)
                {
                    const auto& port = data->m_subscriberList[i];
                    if (port.m_caproServiceID == iox::capro::IdString_t{"DriveIPC"})
                        out << "SUB\t" << i << '\t' << port.m_name.c_str() << '\t'
                            << port.m_caproInstanceID.c_str() << '\t' << port.m_caproEventMethodID.c_str() << '\n';
                }
            });
        });
        queues.take().and_then([&](auto& data) {
            snapshot(path + "/queues.tsv", [&](auto& out) {
                out << "subscriber_index\tfifo_size\tfifo_capacity\tcapro_state\n";
                uint64_t i = 0;
                for (const auto& row : data->subscriberPortChangingDataList)
                    out << i++ << '\t' << row.fifoSize << '\t' << row.fifoCapacity << '\t'
                        << static_cast<int>(row.subscriptionState) << '\n';
            });
        });
        throughput.take().and_then([&](auto& data) {
            snapshot(path + "/throughput.tsv", [&](auto& out) {
                out << "port_id\tpayload_bytes\tchunks_per_minute\tlast_interval_ns\n";
                for (const auto& row : data->m_throughputList)
                    out << row.m_publisherPortID << '\t' << row.m_sampleSize << '\t' << row.m_chunksPerMinute
                        << '\t' << row.m_lastSendIntervalInNanoseconds << '\n';
            });
        });
        snapshot(path + "/discovery.tsv", [&](auto& out) {
            out << "discovered_service\tinstance\tstream\n";
            discovery.findService(iox::capro::IdString_t{"DriveIPC"},
                iox::capro::IdString_t{iox::cxx::TruncateToCapacity, session.c_str()}, iox::cxx::nullopt,
                [&](const iox::capro::ServiceDescription& topic) {
                    out << topic.getServiceIDString().c_str() << '\t' << topic.getInstanceIDString().c_str()
                        << '\t' << topic.getEventIDString().c_str() << '\n';
                }, iox::popo::MessagingPattern::PUB_SUB);
        });
        snapshot(path + "/processes.tsv", [&](auto& out) {
            snapshot(path + "/maps.tsv", [&](auto& maps) {
                out << "pid\truntime\tstate\tthreads\tcpu_one_core_pct\trss_kib\tpss_kib\n";
                maps << "pid\tproc_maps_row\n";
                std::vector<std::pair<int,std::string>> names;
                {
                    std::lock_guard<std::mutex> guard(context.mutex);
                    names = context.current;
                }
                int pid = 0;
                if ((std::ifstream(path + "/roudi.pid") >> pid)
                    && std::none_of(names.begin(), names.end(), [pid](const auto& entry) { return entry.first == pid; }))
                    names.emplace_back(pid, "RouDi");
                for (const auto& item : names) procStats(out, maps, item.first, item.second, context);
            });
        });
        snapshot(path + "/system.tsv", [&](auto& out) {
            out << "metric\tvalue\n";
            struct statvfs shm {};
            if (::statvfs("/dev/shm", &shm) == 0)
                out << "dev_shm_used_bytes\t" << (shm.f_blocks - shm.f_bfree) * shm.f_frsize
                    << "\ndev_shm_capacity_bytes\t" << shm.f_blocks * shm.f_frsize << '\n';
            out << "process_topic_callbacks\t" << context.notifications.load(std::memory_order_relaxed) << '\n';
            std::ifstream info("/proc/meminfo");
            std::string line;
            while (std::getline(info, line))
                if (line.find("Shmem:") == 0 || line.find("MemAvailable:") == 0 || line.find("MemTotal:") == 0)
                    out << line.substr(0, line.find(':')) << "_kiB\t" << std::stol(line.substr(line.find(':') + 1)) << '\n';
        });
        waitUntil(ns() + 350000000);
    }
    return 0;
}
