#include "drive/workload.hpp"
#include "iceoryx_posh/popo/wait_set.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <new>
#include <numeric>
#include <poll.h>
#include <pthread.h>
#include <stdexcept>
#include <sys/eventfd.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

namespace
{
using namespace drive;

void require(bool ok, const char* why)
{
    if (!ok) throw std::runtime_error(why);
}

class Mapping
{
  public:
    Mapping(size_t length, bool named=false) : length_(length)
    {
        int fd=-1;
        if (named)
        {
            const auto name="/drive-continuous-"+std::to_string(getpid());
            fd=::shm_open(name.c_str(),O_CREAT|O_EXCL|O_RDWR,0600);
            require(fd>=0,"shm_open");
            ::shm_unlink(name.c_str());
            if (::ftruncate(fd,length_)!=0) { ::close(fd); throw std::runtime_error("size shared arena"); }
        }
        address_=::mmap(nullptr,length_,PROT_READ|PROT_WRITE,MAP_SHARED|(named ? 0 : MAP_ANONYMOUS),fd,0);
        if (fd>=0) ::close(fd);
        require(address_!=MAP_FAILED,"mmap continuous arena");
    }
    ~Mapping() { ::munmap(address_,length_); }
    void* address() const { return address_; }
  private:
    size_t length_;
    void* address_;
};

constexpr int MAX_READERS=4;
constexpr int MAX_QUEUE=64;
constexpr int MAX_CHUNKS=128;
struct Queue
{
    pthread_cond_t available;
    int items[MAX_QUEUE]{};
    int head=0, size=0;
};
struct Arena
{
    pthread_mutex_t mutex;
    Queue queues[MAX_READERS];
    int refs[MAX_CHUNKS]{};
    int used=0,peak=0;
};

class Guard
{
  public:
    explicit Guard(pthread_mutex_t& lock) : lock_(lock) { check(::pthread_mutex_lock(&lock_)); }
    ~Guard() { ::pthread_mutex_unlock(&lock_); }
    void wait(pthread_cond_t& ready) { check(::pthread_cond_wait(&ready,&lock_)); }
  private:
    void check(int status)
    {
        if (status==EOWNERDEAD)
        {
            ::pthread_mutex_consistent(&lock_);
            ::pthread_mutex_unlock(&lock_);
        }
        require(status==0,"shared queue lock failed or a process exited while holding it");
    }
    pthread_mutex_t& lock_;
};

class Ring
{
  public:
    Ring(unsigned readers,unsigned depth,unsigned chunks,size_t maxBytes,std::atomic<bool>& finished)
        : stride_((sizeof(Header)+maxBytes+63)&~size_t(63)),
          arenaBytes_((sizeof(Arena)+63)&~size_t(63)),
          area_(arenaBytes_+stride_*chunks,true), arena_(new(area_.address()) Arena{}),
          readers_(readers),depth_(depth),chunks_(chunks),finished_(finished)
    {
        pthread_mutexattr_t mutex;
        require(::pthread_mutexattr_init(&mutex)==0,"initialize mutex attributes");
        const bool mutexOk=::pthread_mutexattr_setpshared(&mutex,PTHREAD_PROCESS_SHARED)==0
            && ::pthread_mutexattr_setrobust(&mutex,PTHREAD_MUTEX_ROBUST)==0
            && ::pthread_mutex_init(&arena_->mutex,&mutex)==0;
        ::pthread_mutexattr_destroy(&mutex);
        require(mutexOk,"initialize process-shared mutex");
        pthread_condattr_t cond;
        require(::pthread_condattr_init(&cond)==0,"initialize condition attributes");
        bool condOk=::pthread_condattr_setpshared(&cond,PTHREAD_PROCESS_SHARED)==0;
        for (unsigned i=0;i<readers_ && condOk;++i)
            condOk=::pthread_cond_init(&arena_->queues[i].available,&cond)==0;
        ::pthread_condattr_destroy(&cond);
        require(condOk,"initialize process-shared conditions");
    }
    int reserve()
    {
        Guard guard(arena_->mutex);
        for (unsigned i=0;i<chunks_;++i)
            if (arena_->refs[i]==0)
            {
                arena_->refs[i]=1;
                arena_->peak=std::max(arena_->peak,++arena_->used);
                return i;
            }
        return -1;
    }
    Header* at(int index) const
    {
        return reinterpret_cast<Header*>(static_cast<unsigned char*>(area_.address())+arenaBytes_+index*stride_);
    }
    void publish(int index)
    {
        Guard guard(arena_->mutex);
        for (unsigned i=0;i<readers_;++i)
        {
            auto& q=arena_->queues[i];
            if (q.size==static_cast<int>(depth_)) releaseLocked(pop(q));
            q.items[(q.head+q.size)%depth_]=index;
            ++q.size;
            ++arena_->refs[index];
            ::pthread_cond_signal(&q.available);
        }
        releaseLocked(index);
    }
    int take(unsigned reader)
    {
        Guard guard(arena_->mutex);
        auto& q=arena_->queues[reader];
        while (!q.size && !finished_.load(std::memory_order_acquire)) guard.wait(q.available);
        return q.size ? pop(q) : -1;
    }
    void release(int index)
    {
        Guard guard(arena_->mutex);
        releaseLocked(index);
    }
    void finish()
    {
        Guard guard(arena_->mutex);
        finished_.store(true,std::memory_order_release);
        for (unsigned i=0;i<readers_;++i) ::pthread_cond_signal(&arena_->queues[i].available);
    }
    int peak() const { return arena_->peak; }
  private:
    int pop(Queue& q)
    {
        const auto id=q.items[q.head];
        q.head=(q.head+1)%depth_;
        --q.size;
        return id;
    }
    void releaseLocked(int index)
    {
        if (--arena_->refs[index]==0) --arena_->used;
    }
    size_t stride_,arenaBytes_;
    Mapping area_;
    Arena* arena_;
    unsigned readers_,depth_,chunks_;
    std::atomic<bool>& finished_;
};

uint64_t cpuNs()
{
    timespec t{};
    require(::clock_gettime(CLOCK_PROCESS_CPUTIME_ID,&t)==0,"process CPU clock");
    return uint64_t(t.tv_sec)*1000000000ULL+t.tv_nsec;
}

class Children
{
  public:
    Children() : ready_(::eventfd(0,EFD_SEMAPHORE|EFD_CLOEXEC)) { require(ready_>=0,"eventfd"); }
    ~Children()
    {
        for (const auto pid : processes_) if (pid>0) ::kill(pid,SIGKILL);
        for (const auto pid : processes_)
            if (pid>0) while (::waitpid(pid,nullptr,0)<0 && errno==EINTR) {}
        ::close(ready_);
    }
    void add(pid_t pid) { processes_.push_back(pid); }
    void ready() const
    {
        uint64_t one=1;
        require(::write(ready_,&one,sizeof(one))==sizeof(one),"signal receiver ready");
    }
    void waitReady() const
    {
        for (size_t i=0;i<processes_.size();++i)
        {
            uint64_t one;
            pollfd fd{ready_,POLLIN,0};
            require(::poll(&fd,1,10000)==1 && ::read(ready_,&one,sizeof(one))==sizeof(one),"receiver readiness timeout");
        }
    }
    void join()
    {
        for (auto& pid : processes_)
        {
            int status=0;
            pid_t waited;
            do { waited=::waitpid(pid,&status,0); } while (waited<0 && errno==EINTR);
            require(waited==pid,"wait for continuous receiver");
            pid=-1;
            require(WIFEXITED(status) && WEXITSTATUS(status)==0,"continuous receiver failed");
        }
    }
  private:
    int ready_;
    std::vector<pid_t> processes_;
};

struct Measurements
{
    std::vector<uint64_t> latency;
    uint64_t totalBytes=0,lastSeq=0,maxAge=0,lastCompleted=0;
    void take(const Header& h,uint64_t slowNs)
    {
        const auto reached=ns();
        require(h.magic==MAGIC && h.stream==Kind::Lidar && h.sequence>lastSeq && h.bytes<=MAX_BYTES
                && h.sentNs<=reached,"out-of-order or invalid continuous packet");
        lastSeq=h.sequence;
        latency.push_back(reached-h.sentNs);
        totalBytes+=h.bytes;
        require(fingerprint(bytes(h),h.bytes)==h.reserved,"continuous payload CRC mismatch");
        if (slowNs) waitUntil(ns()+slowNs);
        lastCompleted=ns();
        maxAge=std::max(maxAge,lastCompleted-h.sentNs);
    }
    void save(const std::string& path,unsigned index,uint64_t cpu,bool slow)
    {
        std::sort(latency.begin(),latency.end());
        const auto pct=[&](double f) {
            return latency.empty() ? 0 : latency[static_cast<size_t>(std::ceil(latency.size()*f))-1];
        };
        std::ofstream out(path+"/reader-"+std::to_string(index+1)+".json");
        out << "{\"reader\":" << index+1 << ",\"slow\":" << (slow ? "true" : "false")
            << ",\"received\":" << latency.size() << ",\"bytes\":" << totalBytes
            << ",\"p95_ns\":" << pct(.95) << ",\"p99_ns\":" << pct(.99)
            << ",\"max_ns\":" << pct(1) << ",\"max_completed_ns\":" << maxAge
            << ",\"last_completed_ns\":" << lastCompleted << ",\"cpu_ns\":" << cpu << "}\n";
        out.close();
        require(static_cast<bool>(out),"write reader result");
    }
};

void receiver(const std::string& path,const std::string& session,Ring* ring,const Children& children,
              std::atomic<bool>& finished,unsigned reader,unsigned queue,uint64_t delay)
{
    Measurements data;
    uint64_t begin;
    if (ring)
    {
        children.ready();
        begin=cpuNs();
        for (int id; (id=ring->take(reader))>=0;)
        {
            data.take(*ring->at(id),delay);
            ring->release(id);
        }
    }
    else
    {
        init("continuous-reader");
        iox::popo::SubscriberOptions options;
        options.queueCapacity=queue;
        options.queueFullPolicy=iox::popo::QueueFullPolicy::DISCARD_OLDEST_DATA;
        iox::popo::UntypedSubscriber sub(topic(session,Kind::Lidar),options);
        iox::popo::WaitSet<> waitset;
        require(!waitset.attachState(sub,iox::popo::SubscriberState::HAS_DATA).has_error(),"attach continuous receiver");
        const auto timeout=ns()+8000000000ULL;
        while (sub.getSubscriptionState()!=iox::SubscribeState::SUBSCRIBED && ns()<timeout)
            waitUntil(ns()+2000000ULL);
        require(sub.getSubscriptionState()==iox::SubscribeState::SUBSCRIBED,"continuous subscription timeout");
        children.ready();
        begin=cpuNs();
        while (running())
        {
            auto taken=sub.take();
            if (!taken.has_error())
            {
                Received hold(sub,taken.value());
                data.take(hold.header(),delay);
            }
            else if (finished.load(std::memory_order_acquire))
            {
                // Pair the final empty check with the publisher's completion store.
                taken=sub.take();
                if (taken.has_error()) break;
                Received hold(sub,taken.value());
                data.take(hold.header(),delay);
            }
            else waitset.timedWait(iox::units::Duration::fromMilliseconds(25));
        }
    }
    data.save(path,reader,cpuNs()-begin,delay!=0);
}

void fill(Header* target,const RecordedFrame& frame,uint64_t sequence)
{
    const auto size=static_cast<uint32_t>(frame.payload.size());
    auto* header=new(target) Header{MAGIC,Kind::Lidar,sequence,frame.utc,0,size,frame.checksum};
    std::memcpy(bytes(*header),frame.payload.data(),size);
    header->sentNs=ns();
}

void test(const std::string& method,const Options& opts)
{
    require(method=="shm" || method=="iceoryx","continuous method must be shm or iceoryx");
    const auto rate=opts.number("hz",0,0,2000);
    const auto duration=opts.number("seconds",6,1,120)*1000000000ULL;
    const auto depth=opts.number("queue",4,1,MAX_QUEUE);
    const auto chunks=opts.number("chunks",32,2,MAX_CHUNKS);
    const auto readers=opts.number("consumers",2,1,MAX_READERS);
    const auto lag=opts.number("slow-ms",0,0,1000)*1000000ULL;
    const auto path=opts.get("output");
    require(!path.empty(),"continuous test needs --output");
    const auto source=recordedWorkload(opts.get("manifest"),opts.get("capture"),Kind::Lidar);
    require(source.frames.size()>1,"continuous test needs at least two recorded LiDAR frames");
    Mapping completion(sizeof(std::atomic<bool>));
    auto& finished=*new(completion.address()) std::atomic<bool>(false);
    require(finished.is_lock_free(),"continuous test requires lock-free bool");
    std::unique_ptr<Ring> ring;
    if (method=="shm") ring=std::make_unique<Ring>(readers,depth,chunks,source.maxBytes,finished);
    const auto session="cont-"+std::to_string(getpid());
    Children children;
    for (unsigned index=0;index<readers;++index)
    {
        const auto pid=::fork();
        require(pid>=0,"fork continuous consumer");
        if (pid==0)
        {
            try
            {
                receiver(path,session,ring.get(),children,finished,index,depth,index+1==readers ? lag : 0);
                _exit(0);
            }
            catch (const std::exception& e) { std::cerr << e.what() << '\n'; _exit(1); }
        }
        children.add(pid);
    }
    std::unique_ptr<iox::popo::UntypedPublisher> pub;
    if (!ring)
    {
        init("continuous-publisher");
        pub=std::make_unique<iox::popo::UntypedPublisher>(topic(session,Kind::Lidar));
    }
    children.waitReady();
    const auto begin=ns()+50000000ULL;
    const auto cpu=cpuNs();
    uint64_t offered=0,published=0,failures=0,skipped=0;
    const auto offset=[&](uint64_t index) {
        return rate ? uint64_t(index*1000000000ULL/rate) :
            index/source.frames.size()*source.period+(source.frames[index%source.frames.size()].utc-source.frames.front().utc)*1000;
    };
    for (uint64_t index=0;offset(index)<duration && running();++index)
    {
        const auto target=begin+offset(index);
        waitUntil(target);
        if (!running()) throw std::runtime_error("continuous test interrupted");
        ++offered;
        if (ns()>=begin+std::min<uint64_t>(duration,offset(index+1))) { ++skipped; continue; }
        const auto& frame=source.frames[index%source.frames.size()];
        if (ring)
        {
            const int id=ring->reserve();
            if (id<0) { ++failures; continue; }
            fill(ring->at(id),frame,offered);
            ring->publish(id);
        }
        else
        {
            Loan loan(*pub,frame.payload.size());
            if (!loan.data()) { ++failures; continue; }
            fill(loan.data(),frame,offered);
            loan.publish();
        }
        ++published;
    }
    waitUntil(begin+duration);
    const auto senderCpu=cpuNs()-cpu;
    const auto end=ns();
    if (ring) ring->finish();
    else finished.store(true,std::memory_order_release);
    children.join();
    std::cout << "{\"method\":\"" << method << "\",\"target_hz\":" << rate
              << ",\"offered\":" << offered << ",\"published\":" << published << ",\"loan_failures\":" << failures
              << ",\"schedule_misses\":" << skipped << ",\"send_window_ns\":" << end-begin
              << ",\"begin_ns\":" << begin << ",\"sender_cpu_ns\":" << senderCpu
              << ",\"source_frames\":" << source.frames.size() << ",\"max_payload\":" << source.maxBytes
              << ",\"shm_pool_peak\":" << (ring ? ring->peak() : 0) << "}\n";
}
}

int main(int argc,char** argv)
{
    try
    {
        require(argc>1,"drive-continuous <shm|iceoryx> --manifest FILE|--capture FILE --output DIR");
        test(argv[1],drive::Options(argc,argv));
        return 0;
    }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
