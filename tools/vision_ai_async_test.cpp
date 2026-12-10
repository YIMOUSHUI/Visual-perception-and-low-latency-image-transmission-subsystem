#include "ai/ai_frame_slot.h"
#include "ai/rgb_letterbox_buffers.h"
#include "stream/encode_frame_queue.h"

#include <array>
#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <thread>

namespace
{
using namespace std::chrono_literals;
using namespace vision;

void check(bool condition, const char* message) noexcept
{
    if (condition) { return; }
    std::cerr << message << '\n';
    std::abort();
}

struct Driver
{
    std::mutex mutex;
    std::condition_variable returned;
    std::array<unsigned, 8> dequeues{};
    std::array<unsigned, 8> requeues{};
    AiFrameSlot* probe_queue = nullptr;
    bool stopped = false;

    static bool qbuf(void* owner, unsigned index) noexcept
    {
        auto& driver = *static_cast<Driver*>(owner);
        if (driver.probe_queue)
        {
            // Requires the AI mutex without touching the pool. If QBUF runs
            // under that mutex, the outer test timeout detects the deadlock.
            driver.probe_queue->push({});
        }
        {
            std::lock_guard<std::mutex> lock(driver.mutex);
            check(!driver.stopped, "QBUF after STREAMOFF");
            check(driver.requeues[index] + 1 == driver.dequeues[index], "Duplicate QBUF");
            ++driver.requeues[index];
        }
        driver.returned.notify_one();
        return true;
    }

    V4L2FrameLease next(V4L2FramePool& pool, unsigned sequence, unsigned capacity)
    {
        unsigned index = capacity;
        {
            std::unique_lock<std::mutex> lock(mutex);
            const bool ready = returned.wait_for(lock, 1s, [&]
            {
                for (unsigned i = 0; i < capacity; ++i)
                {
                    if (dequeues[i] == requeues[i])
                    {
                        index = i;
                        return true;
                    }
                }
                return false;
            });
            check(ready, "Driver starved");
            ++dequeues[index];
        }
        VideoFrameView frame{};
        frame.sequence = sequence;
        frame.buffer_index = index;
        unsigned in_flight = 0;
        auto lease = pool.acquire(index, frame, in_flight);
        check(lease && in_flight <= capacity - 2, "Insufficient buffers left for driver");
        return lease;
    }

    bool wasReturned(unsigned index)
    {
        std::lock_guard<std::mutex> lock(mutex);
        return requeues[index] == dequeues[index];
    }

    void finish(V4L2FramePool& pool)
    {
        pool.drainAndStop([&]
        {
            std::lock_guard<std::mutex> lock(mutex);
            check(dequeues == requeues, "A lease was not returned");
            stopped = true;
        });
        check(stopped, "STREAMOFF did not run");
    }
};

void overwriteWhileInferenceBusy()
{
    constexpr unsigned capacity = 8;
    AiFrameSlot queue;
    Driver driver;
    driver.probe_queue = &queue;
    V4L2FramePool pool(capacity, &driver, Driver::qbuf);
    pool.start();
    queue.open();

    auto first = driver.next(pool, 0, capacity);
    const auto first_index = first.view().buffer_index;
    check(queue.push(std::move(first)) == AiFrameSlot::Submit::Queued, "First frame not queued");
    std::promise<void> inference_started;
    std::promise<void> release_inference;
    auto resume = release_inference.get_future();
    std::thread ai([&]
    {
        AiFrameSlot::Item item;
        AiFrameSlot::Clock::time_point dequeued;
        check(queue.pop(item, dequeued), "First frame not dequeued");
        const auto mock_preprocess = [&](const VideoFrameView& frame) noexcept
        {
            check(!driver.wasReturned(frame.buffer_index), "Lease released during preprocessing");
            return frame.sequence;
        };
        const auto sequence = queue.preprocess(item, mock_preprocess);
        const auto mock_inference = [&]
        {
            check(!item.lease && driver.wasReturned(first_index) && sequence == 0,
                  "Inference started with a camera lease held");
            inference_started.set_value();
            resume.wait();
        };
        mock_inference();
        check(queue.pop(item, dequeued), "Latest frame not dequeued");
        check(queue.preprocess(item, mock_preprocess) == 10, "AI consumed a stale frame");
    });

    inference_started.get_future().wait();
    unsigned replacements = 0;
    unsigned previous_index = 0;
    for (unsigned sequence = 1; sequence <= 10; ++sequence)
    {
        auto lease = driver.next(pool, sequence, capacity);
        const auto index = lease.view().buffer_index;
        const auto status = queue.push(std::move(lease));
        if (status == AiFrameSlot::Submit::Replaced)
        {
            check(driver.wasReturned(previous_index), "Overwritten lease not immediately returned");
            ++replacements;
        }
        else { check(sequence == 1 && status == AiFrameSlot::Submit::Queued, "Unexpected queue result"); }
        previous_index = index;
    }
    check(replacements == 9, "Wrong replacement count");
    release_inference.set_value();
    ai.join();

    auto remaining = driver.next(pool, 11, capacity);
    const auto remaining_index = remaining.view().buffer_index;
    queue.push(std::move(remaining));
    queue.close();
    check(driver.wasReturned(remaining_index), "Close left a pending lease");
    driver.finish(pool);
}

void dualConsumerStress(unsigned capacity)
{
    Driver driver;
    V4L2FramePool pool(capacity, &driver, Driver::qbuf);
    pool.start();
    EncodeFrameQueue encoder;
    AiFrameSlot ai;
    const auto generation = encoder.open(capacity, true);
    ai.open();
    std::thread encode_thread([&]
    {
        EncodeFrameQueue::Item item;
        while (encoder.pop(item))
        {
            std::this_thread::sleep_for(30us);
            encoder.finish(item);
        }
    });
    std::thread ai_thread([&]
    {
        AiFrameSlot::Item item;
        AiFrameSlot::Clock::time_point dequeued;
        while (ai.pop(item, dequeued))
        {
            ai.preprocess(item, [](const VideoFrameView&) noexcept
            {
                std::this_thread::sleep_for(30us);
                return false; // Failure must release the lease as well.
            });
            check(!item.lease, "Failed preprocessing kept a lease");
            std::this_thread::sleep_for(30us);
        }
    });
    std::thread capture([&]
    {
        for (unsigned sequence = 0; sequence < 5000; ++sequence)
        {
            auto lease = driver.next(pool, sequence, capacity);
            encoder.push(lease, EncodeFrameQueue::Clock::now(), generation);
            const auto status = ai.push(lease.retain());
            if (capacity == 4) { check(status == AiFrameSlot::Submit::BudgetSkipped, "AI exceeded 4-buffer budget"); }
            if (sequence % 10 == 0) { std::this_thread::sleep_for(20us); }
        }
    });
    capture.join();
    ai.close();
    encoder.close();
    ai_thread.join();
    encode_thread.join();
    driver.finish(pool);
}

void reusableRgbAndPadding()
{
    RgbLetterboxBuffers pair;
    pair.initialize();
    auto& a = pair.next();
    auto& b = pair.next();
    const std::array<std::uint8_t*, 2> expected{a.data(), b.data()};
    check(a.data() != b.data(), "A/B buffers alias");
    const auto wide = RgbLetterboxBuffer::layout(1920, 1080);
    const auto wide_same_rect = RgbLetterboxBuffer::layout(1280, 720);
    const auto tall = RgbLetterboxBuffer::layout(1080, 1920);
    check(wide.content_height == 360 && wide.pad_top == 140, "Wrong letterbox layout");
    for (unsigned i = 0; i < 16; ++i)
    {
        auto& buffer = pair.next();
        check(buffer.size() == RgbLetterboxBuffer::bytes && buffer.data() == expected[i % 2],
              "RGB storage changed during reuse");
        buffer.prepare(i % 4 >= 2 ? wide_same_rect : wide);
        auto* content = buffer.data() + wide.pad_top * 640 * 3;
        if (i >= 2) { check(*content == 29, "Unchanged layout cleared previous content"); }
        std::fill(content, content + wide.content_height * 640 * 3, 29);
        const auto gray = [](std::uint8_t value) { return value == 114; };
        check(std::all_of(buffer.data(), content, gray) &&
              std::all_of(content + wide.content_height * 640 * 3, buffer.data() + buffer.size(), gray),
              "Gray padding was overwritten");
    }
    for (auto* buffer : {&a, &b})
    {
        auto* pixels = buffer->data();
        buffer->prepare(tall);
        check(buffer->data() == pixels && std::all_of(pixels, pixels + buffer->size(),
              [](std::uint8_t value) { return value == 114; }), "Layout change did not restore gray");
    }
}
}

int main()
{
    static_assert(frameConsumerBudget(4).encode == 1 && frameConsumerBudget(4).ai == 0);
    static_assert(frameConsumerBudget(5).encode == 1 && frameConsumerBudget(5).ai == 1);
    static_assert(frameConsumerBudget(6).encode == 2 && frameConsumerBudget(6).ai == 1);
    static_assert(frameConsumerBudget(7).encode == 2 && frameConsumerBudget(7).ai == 2);
    static_assert(frameConsumerBudget(8).encode == 3 && frameConsumerBudget(8).ai == 2);
    overwriteWhileInferenceBusy();
    for (unsigned capacity = 4; capacity <= 8; ++capacity) { dualConsumerStress(capacity); }
    reusableRgbAndPadding();
    std::cout << "P2 AI lease, joint pool budget and reusable RGB tests passed\n";
}
