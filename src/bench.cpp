#include "drive/workload.hpp"
#include "iceoryx_posh/popo/wait_set.hpp"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <numeric>
#include <poll.h>
#include <stdexcept>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace
{
using namespace drive;
enum class Method { Pipe, Socket, Shm, Iceoryx };
struct Ack { uint64_t sequence, reached; uint32_t crc; };
struct Channel { int data[2]{-1,-1}; int ack[2]{-1,-1}; pid_t pid = -1; };

void ensure(bool ok, const char* error)
{
    if (!ok) throw std::runtime_error(error);
}
void transfer(int fd, void* buf, size_t count, bool write)
{
    auto* position = static_cast<unsigned char*>(buf);
    while (count)
    {
        struct pollfd pollable{fd, static_cast<short>(write ? POLLOUT : POLLIN), 0};
        const auto ready = ::poll(&pollable, 1, 8000);
        if (ready < 0 && errno == EINTR) continue;
        ensure(ready > 0, "IPC transport timeout");
        const auto want = count;
        const auto done = write ? ::write(fd, position, want) : ::read(fd, position, want);
        if (done < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        ensure(done > 0, "IPC transport disconnected");
        position += done;
        count -= static_cast<size_t>(done);
    }
}
void drop(int& fd) { if (fd >= 0) { ::close(fd); fd = -1; } }

class Links
{
  public:
    explicit Links(size_t count) : channels(count) {}
    ~Links()
    {
        for (auto& link : channels)
        {
            for (int& fd : link.data) drop(fd);
            for (int& fd : link.ack) drop(fd);
            if (link.pid > 0)
            {
                ::kill(link.pid, SIGKILL);
                while (::waitpid(link.pid, nullptr, 0) < 0 && errno == EINTR) {}
            }
        }
    }
    std::vector<Channel> channels;
};

class Shared
{
  public:
    Shared(bool use, uint32_t bytes) : length_(sizeof(std::atomic<uint64_t>) + sizeof(Header) + bytes)
    {
        if (!use) return;
        const std::string object = "/drivebench-" + std::to_string(getpid());
        const auto fd = ::shm_open(object.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        ensure(fd >= 0, "shm_open");
        ::shm_unlink(object.c_str());
        if (::ftruncate(fd, length_) == 0)
            buffer_ = ::mmap(nullptr, length_, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        ::close(fd);
        ensure(buffer_ != MAP_FAILED, "shared mmap");
        published_ = new(buffer_) std::atomic<uint64_t>(0);
        ensure(published_->is_lock_free(), "bench requires lock-free uint64_t atomics");
    }
    ~Shared() { if (buffer_ != MAP_FAILED) ::munmap(buffer_, length_); }
    Header* data() const
    {
        static_assert(sizeof(std::atomic<uint64_t>) % alignof(Header) == 0, "unaligned shared payload");
        return reinterpret_cast<Header*>(static_cast<unsigned char*>(buffer_) + sizeof(std::atomic<uint64_t>));
    }
    void publish(uint64_t n) { published_->store(n, std::memory_order_release); }
    void expect(uint64_t n) { ensure(published_->load(std::memory_order_acquire) == n, "shared publication order"); }
  private:
    size_t length_;
    void* buffer_ = MAP_FAILED;
    std::atomic<uint64_t>* published_ = nullptr;
};

Ack receiveFrame(const Header& h, uint64_t seq, uint32_t size, uint64_t utc, uint64_t delay)
{
    const auto at = ns();
    ensure(h.magic == MAGIC && h.sequence == seq && h.bytes == size && h.utcUs == utc, "invalid benchmark message");
    const auto checksum = fingerprint(bytes(h), size);
    if (delay) waitUntil(ns() + delay);
    return {seq, at, checksum};
}

const RecordedFrame* atSequence(const RecordedWorkload& source,uint64_t sequence)
{
    return source.frames.empty() ? nullptr : &source.frames[(sequence-1)%source.frames.size()];
}

void child(Method method, Channel link, Shared& shared, const std::string& session, uint32_t capacity,
           const RecordedWorkload& source, uint64_t count, uint64_t delay)
{
    Ack reply{};
    if (method == Method::Iceoryx)
    {
        init("bench-rx");
        iox::popo::SubscriberOptions options;
        options.queueCapacity = 1;
        options.queueFullPolicy = iox::popo::QueueFullPolicy::BLOCK_PRODUCER;
        iox::popo::UntypedSubscriber sub(topic(session, Kind::Stress), options);
        iox::popo::WaitSet<> wait;
        ensure(!wait.attachState(sub, iox::popo::SubscriberState::HAS_DATA).has_error(), "attach receiver");
        const auto expiry = ns() + 5000000000;
        while (sub.getSubscriptionState() != iox::SubscribeState::SUBSCRIBED && ns() < expiry)
            waitUntil(ns() + 2000000);
        ensure(sub.getSubscriptionState() == iox::SubscribeState::SUBSCRIBED, "bench subscription timeout");
        transfer(link.ack[1], &reply, sizeof(reply), true);
        for (uint64_t seq = 1; seq <= count; ++seq)
        {
            const auto* frame=atSequence(source,seq);
            wait.timedWait(iox::units::Duration::fromSeconds(8));
            auto msg = sub.take();
            ensure(!msg.has_error(), "bench iceoryx take timeout");
            {
                Received value(sub,msg.value());
                reply=receiveFrame(value.header(),seq,frame ? frame->payload.size() : capacity,frame ? frame->utc : 0,delay);
            }
            transfer(link.ack[1], &reply, sizeof(reply), true);
        }
        return;
    }

    std::vector<uint64_t> storage((sizeof(Header) + capacity + 7) / 8);
    auto* packet = new(storage.data()) Header{};
    transfer(link.ack[1], &reply, sizeof(reply), true);
    for (uint64_t seq = 1; seq <= count; ++seq)
    {
        const auto* frame=atSequence(source,seq);
        const uint32_t size=frame ? frame->payload.size() : capacity;
        const auto utc=frame ? frame->utc : 0;
        if (method == Method::Shm)
        {
            char signal = 0;
            transfer(link.data[0], &signal, 1, false);
            shared.expect(seq);
            reply = receiveFrame(*shared.data(), seq, size, utc, delay);
        }
        else
        {
            transfer(link.data[0], packet, sizeof(Header) + size, false);
            reply = receiveFrame(*packet, seq, size, utc, delay);
        }
        transfer(link.ack[1], &reply, sizeof(reply), true);
    }
}

Method choose(const std::string& method)
{
    if (method == "pipe") return Method::Pipe;
    if (method == "uds") return Method::Socket;
    if (method == "shm") return Method::Shm;
    if (method == "iceoryx") return Method::Iceoryx;
    throw std::runtime_error("method: pipe|uds|shm|iceoryx");
}

void benchmark(const std::string& label, const Options& args)
{
    const auto method = choose(label);
    auto capacity = static_cast<uint32_t>(args.number("bytes", 1048576, 64, MAX_BYTES));
    const auto manifest=args.get("manifest");
    const auto capture=args.get("capture");
    const auto payloadFile=args.get("payload");
    const auto stream=kind(args.get("stream","lidar"));
    RecordedWorkload source;
    ensure(!((!manifest.empty() || !capture.empty()) && !payloadFile.empty()),"use one input source");
    if (!manifest.empty() || !capture.empty())
    {
        source=recordedWorkload(manifest,capture,stream);
        capacity=source.maxBytes;
    }
    else if (!payloadFile.empty())
    {
        std::ifstream file(payloadFile, std::ios::binary | std::ios::ate);
        const auto n = file.tellg();
        ensure(n >= 64 && n <= MAX_BYTES, "invalid real benchmark payload size");
        RecordedFrame frame{0,0,std::vector<unsigned char>(static_cast<size_t>(n))};
        file.seekg(0);
        ensure(static_cast<bool>(file.read(reinterpret_cast<char*>(frame.payload.data()), n)), "cannot load real benchmark payload");
        capacity=static_cast<uint32_t>(n);
        frame.checksum=fingerprint(frame.payload.data(),capacity);
        source.frames.push_back(std::move(frame));
    }
    const auto count = args.number("samples", 100, 2, 50000);
    const auto every = 1000000000 / args.number("hz", 100, 1, 50000);
    const auto delay = args.number("delay-ms", 0, 0, 4000) * 1000000;
    const auto session = "bench" + std::to_string(getpid());
    Shared memory(method == Method::Shm, capacity);
    Links links(args.number("consumers", 2, 1, 12));
    for (auto& link : links.channels)
    {
        ensure(::pipe(link.ack) == 0, "ack pipe");
        if (method == Method::Socket)
            ensure(::socketpair(AF_UNIX, SOCK_STREAM, 0, link.data) == 0, "socketpair");
        else if (method != Method::Iceoryx)
            ensure(::pipe(link.data) == 0, "data pipe");
        for (const int fd : {link.data[0], link.data[1], link.ack[0], link.ack[1]})
            if (fd >= 0) ensure(::fcntl(fd, F_SETFL, O_NONBLOCK) == 0, "nonblocking transport");
    }
    for (auto& link : links.channels)
    {
        link.pid = ::fork();
        ensure(link.pid >= 0, "fork failed");
        if (link.pid == 0)
        {
            for (auto& other : links.channels)
            {
                drop(other.ack[0]); drop(other.data[1]);
                if (&link != &other) { drop(other.ack[1]); drop(other.data[0]); }
            }
            try { child(method,link,memory,session,capacity,source,count,delay); }
            catch (const std::exception& e) { std::cerr << e.what() << '\n'; _exit(1); }
            _exit(0);
        }
    }
    for (auto& link : links.channels) { drop(link.ack[1]); drop(link.data[0]); }
    std::unique_ptr<iox::popo::UntypedPublisher> publisher;
    if (method == Method::Iceoryx)
    {
        init("bench-tx");
        iox::popo::PublisherOptions options;
        options.subscriberTooSlowPolicy = iox::popo::ConsumerTooSlowPolicy::WAIT_FOR_CONSUMER;
        publisher.reset(new iox::popo::UntypedPublisher(topic(session, Kind::Stress), options));
    }
    for (auto& link : links.channels)
    {
        Ack ready{};
        transfer(link.ack[0], &ready, sizeof(ready), false);
    }
    std::vector<uint64_t> body((sizeof(Header) + capacity + 7) / 8);
    std::vector<uint64_t> timings;
    uint64_t schedulesLate = 0, totalBytes=0, signature=14695981039346656037ULL;
    const auto start = ns() + 50000000;
    for (uint64_t seq = 1; seq <= count; ++seq)
    {
        const auto target = start + (seq - 1) * every;
        waitUntil(target);
        ensure(running(), "interrupted");
        if (ns() > target + every) ++schedulesLate;
        const auto* frame=atSequence(source,seq);
        const auto size=frame ? static_cast<uint32_t>(frame->payload.size()) : capacity;
        const auto utc=frame ? frame->utc : 0;
        std::unique_ptr<Loan> loan;
        Header* packet = nullptr;
        if (publisher)
        {
            loan.reset(new Loan(*publisher, size));
            packet = loan->data();
            ensure(packet, "iceoryx loan failure");
        }
        else
            packet = new(method == Method::Shm ? static_cast<void*>(memory.data()) : body.data()) Header{};
        auto* payload = const_cast<unsigned char*>(bytes(*packet));
        const auto pattern = static_cast<int>(seq & 255U);
        if (frame) std::memcpy(payload,frame->payload.data(),size);
        else std::memset(payload,pattern,size);
        const auto expectedCrc = fingerprint(payload, size);
        ensure(!frame || frame->checksum==expectedCrc,"recorded benchmark source CRC changed");
        signature=(signature^expectedCrc)*1099511628211ULL;
        signature=(signature^size)*1099511628211ULL;
        signature=(signature^utc)*1099511628211ULL;
        totalBytes+=size;
        const auto sent = ns();
        *packet = {MAGIC, Kind::Stress, seq, utc, sent, size, 0};
        if (loan) loan->publish();
        else
        {
            if (method == Method::Shm) memory.publish(seq);
            for (auto& link : links.channels)
            {
                char signal = 1;
                if (method == Method::Shm) transfer(link.data[1], &signal, 1, true);
                else transfer(link.data[1], packet, sizeof(Header) + size, true);
            }
        }
        for (auto& receiver : links.channels)
        {
            Ack done{};
            transfer(receiver.ack[0], &done, sizeof(done), false);
            ensure(done.sequence == seq && done.reached >= sent && done.crc == expectedCrc,
                   "bench ack mismatch");
            timings.push_back(done.reached - sent);
        }
    }
    const auto seconds = (ns() - start) / 1e9;
    for (auto& link : links.channels)
    {
        int code = 0;
        ensure(::waitpid(link.pid, &code, 0) == link.pid, "waitpid failed");
        link.pid = -1;
        ensure(WIFEXITED(code) && WEXITSTATUS(code) == 0, "child failed");
    }
    std::sort(timings.begin(), timings.end());
    auto p = [&](double percentile) { return timings[static_cast<size_t>(std::ceil(percentile * timings.size())) - 1]; };
    const auto deliveredBytes=totalBytes*links.channels.size();
    std::cout << "{\"method\":\"" << label << "\",\"bytes\":" << capacity << ",\"samples\":" << count
              << ",\"recorded_frames\":" << source.frames.size() << ",\"delivered_bytes\":" << deliveredBytes
              << ",\"payload_signature\":\"" << std::hex << signature << std::dec << '"'
              << ",\"consumers\":" << links.channels.size() << ",\"target_hz\":" << 1e9 / every
              << ",\"delay_ms\":" << delay / 1000000 << ",\"deliveries\":" << timings.size()
              << ",\"missed_schedule_slots\":" << schedulesLate
              << ",\"avg_ns\":" << std::accumulate(timings.begin(), timings.end(), 0.0) / timings.size()
              << ",\"p95_ns\":" << p(.95) << ",\"p99_ns\":" << p(.99) << ",\"max_ns\":" << timings.back()
              << ",\"mib_s\":" << static_cast<double>(deliveredBytes) / (seconds * 1048576)
              << "}\n";
}
}
int main(int argc, char** argv)
{
    try
    {
        std::signal(SIGPIPE, SIG_IGN);
        ensure(argc > 1, "drive-bench <pipe|uds|shm|iceoryx> [--bytes N --samples N --consumers N --hz N]");
        benchmark(argv[1], drive::Options(argc, argv));
        return 0;
    }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
