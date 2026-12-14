// Single-thread benchmark of the Classic 2.0.8 building blocks used by the ports.
// No daemon, disk I/O, notification, process scheduling or image processing in the loop.
#include "iceoryx_posh/internal/popo/building_blocks/chunk_receiver.hpp"
#include "iceoryx_posh/internal/popo/building_blocks/chunk_sender.hpp"
#include "iceoryx_posh/internal/popo/ports/publisher_port_data.hpp"
#include "iceoryx_posh/mepoo/mepoo_config.hpp"
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <new>
#include <stdexcept>
#include <vector>

namespace
{
using namespace iox::popo;
using SenderData = PublisherPortData::ChunkSenderData_t;
using ReceiverData = SubscriberPortData::ChunkReceiverData_t;
constexpr uint32_t ITERATIONS = 100000;

double measure(unsigned readers, unsigned history)
{
    std::vector<uint64_t> memory(16384);
    iox::posix::Allocator allocator(memory.data(), memory.size() * sizeof(uint64_t));
    iox::mepoo::MePooConfig config;
    config.addMemPool({128, 16});
    iox::mepoo::MemoryManager manager;
    manager.configureMemoryManager(config, allocator, allocator);

    SenderData data(&manager, ConsumerTooSlowPolicy::DISCARD_OLDEST_DATA, history);
    ChunkSender<SenderData> sender(&data);
    std::vector<std::unique_ptr<ReceiverData>> queues;
    std::vector<ChunkReceiver<ReceiverData>> receivers;
    for (unsigned i = 0; i < readers; ++i)
    {
        queues.emplace_back(new ReceiverData(iox::cxx::VariantQueueTypes::SoFi_MultiProducerSingleConsumer,
                                             QueueFullPolicy::DISCARD_OLDEST_DATA));
        if (sender.tryAddQueue(queues.back().get()).has_error()) throw std::runtime_error("queue registration");
        receivers.emplace_back(queues.back().get());
    }

    const UniquePortId id;
    const auto run = [&](uint32_t count) {
        for (uint64_t i = 0; i < count; ++i)
        {
            auto loan = sender.tryAllocate(id, sizeof(i), alignof(uint64_t),
                                           iox::CHUNK_NO_USER_HEADER_SIZE, iox::CHUNK_NO_USER_HEADER_ALIGNMENT);
            if (loan.has_error()) throw std::runtime_error("allocation");
            auto* header = loan.value();
            new (header->userPayload()) uint64_t(i);
            if (sender.send(header) != readers) throw std::runtime_error("delivery count");
            for (auto& receiver : receivers)
            {
                auto sample = receiver.tryGet();
                if (sample.has_error() || sample.value() != header
                    || *static_cast<const uint64_t*>(sample.value()->userPayload()) != i)
                    throw std::runtime_error("unexpected sample");
                receiver.release(sample.value());
            }
        }
    };
    run(5000);
    const auto start = std::chrono::steady_clock::now();
    run(ITERATIONS);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    sender.removeAllQueues();
    sender.releaseAll();
    if (manager.getMemPoolInfo(0).m_usedChunks != 0) throw std::runtime_error("retained chunk");
    return std::chrono::duration<double, std::nano>(elapsed).count() / ITERATIONS;
}
}

int main()
{
    try
    {
        std::cout << "readers,history,iterations,ns_per_message\n";
        for (unsigned history : {0u, 4u})
            for (unsigned readers : {1u, 3u, 8u})
                std::cout << readers << ',' << history << ',' << ITERATIONS << ',' << measure(readers, history) << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
