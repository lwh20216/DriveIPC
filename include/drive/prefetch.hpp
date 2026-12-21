#pragma once

#include "drive/core.hpp"
#include <array>
#include <condition_variable>
#include <cstring>
#include <exception>
#include <mutex>
#include <thread>

namespace drive
{
// One producer and one consumer, one pass through the immutable event list.
// No shared-memory loans are held during read-ahead or replay pauses.
class Prefetch
{
  public:
    Prefetch(const Dataset& source, const std::vector<Event>& frames)
        : worker_([this,&source,&frames] { produce(source,frames); }) {}

    ~Prefetch()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        changed_.notify_one();
        worker_.join();
    }

    // A failed loan also consumes its slot, without copying.
    uint64_t pop(void* target)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock,[this] { return consumed_ < produced_ || failure_; });
        if (consumed_ == produced_) std::rethrow_exception(failure_);
        const auto& slot = slots_[consumed_ % slots_.size()];
        lock.unlock();
        if (target) std::memcpy(target,slot.data.data(),slot.data.size());
        const auto elapsed = slot.readNs;
        lock.lock();
        ++consumed_;
        lock.unlock();
        changed_.notify_one();
        return elapsed;
    }

  private:
    void produce(const Dataset& source, const std::vector<Event>& frames)
    {
        try
        {
            for (const auto& frame : frames)
            {
                std::unique_lock<std::mutex> lock(mutex_);
                changed_.wait(lock,[this] { return stop_ || produced_-consumed_ < slots_.size(); });
                if (stop_) return;
                auto& slot = slots_[produced_ % slots_.size()];
                lock.unlock();
                slot.data.resize(frame.size);
                const auto start = ns();
                source.read(frame,slot.data.data());
                slot.readNs = ns()-start;
                lock.lock();
                ++produced_;
                lock.unlock();
                changed_.notify_one();
            }
        }
        catch (...)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            failure_ = std::current_exception();
            changed_.notify_one();
        }
    }

    struct Slot { std::vector<unsigned char> data; uint64_t readNs = 0; };
    std::array<Slot,2> slots_;
    size_t produced_ = 0, consumed_ = 0;
    bool stop_ = false;
    std::exception_ptr failure_;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::thread worker_;
};
} // namespace drive
