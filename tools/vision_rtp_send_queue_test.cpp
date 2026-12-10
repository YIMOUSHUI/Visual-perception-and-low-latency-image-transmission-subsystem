#include "stream/rtp_send_queue.h"

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace
{

void check(bool condition)
{
    if (!condition) { std::abort(); }
}

void fill(vision::EncodedPacketItem& item, std::uint32_t generation, bool idr, std::uint8_t id)
{
    item.session_gen = generation;
    item.is_idr = idr;
    item.h264.assign(1, id);
}

void verifyGop()
{
    vision::RtpSendQueue queue;
    vision::EncodedPacketItem producer, consumer;
    producer.h264.reserve(32);
    consumer.h264.reserve(32);
    const auto generation = queue.start(32);
    check(generation != 0);
    for (std::size_t index = 0; index < queue.capacity; ++index)
    {
        fill(producer, generation, index == 0, static_cast<std::uint8_t>(index));
        const auto result = queue.push(producer);
        check(result.depth == index + 1 && result.dropped == 0);
    }
    fill(producer, generation, false, 90);
    check(queue.push(producer).dropped == 1);
    check(queue.pop(consumer, generation) && consumer.is_idr && consumer.h264.front() == 0);
    check(queue.push(producer).dropped == 1);
    fill(producer, generation, true, 91);
    check(queue.push(producer).depth == queue.capacity);
    fill(producer, generation, true, 92);
    const auto replace = queue.push(producer);
    check(replace.dropped == queue.capacity && replace.depth == 1);
    check(queue.pop(consumer, generation) && consumer.is_idr && consumer.h264.front() == 92);
    fill(producer, generation, false, 93);
    check(queue.push(producer).dropped == 0);
    check(queue.pop(consumer, generation) && !consumer.is_idr && consumer.h264.front() == 93);
    check(!queue.pop(consumer, generation));
    fill(producer, generation, true, 94);
    check(queue.push(producer).depth == 1);
    queue.close();
    check(!queue.isCurrent(generation) && !queue.pop(consumer, generation));
    const auto next = queue.start(32);
    check(next != generation && !queue.isCurrent(generation));
    check(queue.push(producer).depth == 0 && !queue.pop(consumer, next));
    fill(producer, next, true, 95);
    check(queue.push(producer).depth == 1);
    check(!queue.pop(consumer, generation));
    check(queue.pop(consumer, next) && consumer.session_gen == next && consumer.h264.front() == 95);
    queue.close();
}

void verifyConcurrentStop()
{
    vision::RtpSendQueue queue;
    for (unsigned round = 0; round < 8; ++round)
    {
        const auto generation = queue.start(32);
        std::atomic<unsigned> attempts{0};
        std::atomic<bool> received{false};
        std::thread producer([&]()
        {
            vision::EncodedPacketItem item;
            item.h264.reserve(32);
            for (unsigned index = 0; queue.isCurrent(generation); ++index)
            {
                fill(item, generation, index % 13 == 0, static_cast<std::uint8_t>(index));
                item.capture_timestamp_us = index;
                queue.push(item);
                attempts.fetch_add(1, std::memory_order_relaxed);
            }
        });
        std::thread consumer([&]()
        {
            vision::EncodedPacketItem item;
            item.h264.reserve(32);
            std::uint64_t previous = 0;
            bool seen = false;
            while (queue.wait(generation))
            {
                if (queue.pop(item, generation))
                {
                    check(item.session_gen == generation && item.h264.size() == 1);
                    check(!seen || item.capture_timestamp_us > previous);
                    check(item.h264.front() == static_cast<std::uint8_t>(item.capture_timestamp_us));
                    previous = item.capture_timestamp_us;
                    seen = true;
                    received.store(true);
                }
            }
        });
        const auto deadline = vision::RtpSendQueue::Clock::now() + std::chrono::seconds(2);
        while (attempts.load() < 1000 || !received.load())
        {
            check(vision::RtpSendQueue::Clock::now() < deadline);
            std::this_thread::yield();
        }
        queue.close();
        producer.join();
        consumer.join();
    }
    const auto generation = queue.start(32);
    std::thread sleeper([&]()
    {
        check(!queue.waitUntil(generation, vision::RtpSendQueue::Clock::now() + std::chrono::seconds(30)));
    });
    queue.close();
    sleeper.join();
}

}

int main()
{
    verifyGop();
    verifyConcurrentStop();
    std::cout << "RTP send queue tests passed\n";
}
