#include "camera/capture_stop_event.h"
#include "camera/v4l2_frame_pool.h"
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
using vision::CapturePoll;
using vision::CaptureStopEvent;
using vision::EncodeFrameQueue;
using vision::V4L2FrameLease;
using vision::V4L2FramePool;

void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::cerr << message << '\n';
        std::abort();
    }
}

struct Driver
{
    std::array<unsigned, 6> returns{};
    bool stopped = false;
    static bool qbuf(void* self, unsigned index) noexcept
    {
        auto& driver = *static_cast<Driver*>(self);
        check(!driver.stopped, "QBUF after STREAMOFF");
        ++driver.returns[index];
        return true;
    }
};

V4L2FrameLease frame(V4L2FramePool& pool, unsigned index, unsigned seq, unsigned in_flight)
{
    VideoFrameView view{};
    view.sequence = seq;
    unsigned actual = 0;
    auto lease = pool.acquire(index, view, actual);
    check(lease && actual == in_flight, "Wrong frame pool in-flight count");
    return lease;
}

void multipleConsumers()
{
    Driver driver;
    V4L2FramePool pool(6, &driver, Driver::qbuf);
    pool.start();
    auto producer = frame(pool, 0, 24, 1);
    auto ai = producer.retain();
    auto encoder = producer;
    producer.reset();
    check(driver.returns[0] == 0, "Early QBUF after producer release");
    std::promise<void> ready;
    const auto release = ready.get_future().share();
    std::thread first([lease = std::move(ai), release]() mutable
    {
        release.wait();
        check(lease.view().sequence == 24, "Incorrect AI lease");
        lease.reset();
    });
    std::thread second([lease = std::move(encoder), release]() mutable
    {
        release.wait();
        check(lease.view().sequence == 24, "Incorrect encoder lease");
        lease.reset();
    });
    ready.set_value();
    first.join();
    second.join();
    check(driver.returns[0] == 1, "Final release must QBUF exactly once");
    pool.drainAndStop([&] { driver.stopped = true; });
}

void overflowKeepsLatest()
{
    Driver driver;
    V4L2FramePool pool(6, &driver, Driver::qbuf);
    pool.start();
    EncodeFrameQueue queue;
    const auto generation = queue.open(6);
    for (unsigned i = 0; i < 10; ++i)
    {
        const auto index = i % 3;
        auto lease = frame(pool, index, i, std::min(i + 1, 3u));
        const auto dropped = queue.push(lease, {}, generation);
        check(dropped == (i >= 2 ? 1u : 0u), "Wrong raw queue drop count");
        if (i >= 2)
        {
            check(driver.returns[(i - 2) % 3] == (i - 2) / 3 + 1, "Eviction did not QBUF immediately");
        }
    }
    EncodeFrameQueue::Item item;
    for (unsigned seq : {8, 9})
    {
        check(queue.pop(item) && item.lease.view().sequence == seq, "Queue lost one of the newest frames");
        queue.finish(item);
    }
    queue.close();
    const auto next_generation = queue.open(4);
    {
        auto lease = frame(pool, 0, 10, 1);
        queue.push(lease, {}, generation);
        queue.push(lease, {}, next_generation);
    }
    check(queue.pop(item) && item.lease.view().sequence == 10, "Wrong restart frame");
    {
        auto lease = frame(pool, 1, 11, 2);
        check(queue.push(lease, {}, next_generation) == 1, "Four buffers must reserve two for ISP");
    }
    queue.finish(item);
    queue.close();
    pool.drainAndStop([&] { driver.stopped = true; });
}

void stopWakesPoll()
{
    CaptureStopEvent event;
    check(event.prepare(), "Cannot create capture stop event");
    auto waiting = std::async(std::launch::async, [&]
    {
        return vision::waitForCapture(-1, event.fd(), 2000);
    });
    check(waiting.wait_for(10ms) == std::future_status::timeout, "Poll did not block");
    const auto start = std::chrono::steady_clock::now();
    event.signal();
    check(waiting.get() == CapturePoll::Stopped, "Poll did not report stop");
    const auto elapsed = std::chrono::steady_clock::now() - start;
    check(elapsed < 50ms, "Stop did not wake poll within 50 ms");
    check(event.prepare() && vision::waitForCapture(-1, event.fd(), 0) == CapturePoll::Timeout,
          "Restart did not drain capture stop event");
    std::cout << "Capture poll wake: "
              << std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count()
              << " us\n";
}

void drainBeforeStop()
{
    Driver driver;
    V4L2FramePool pool(6, &driver, Driver::qbuf);
    pool.start();
    auto lease = frame(pool, 0, 1, 1);
    auto draining = std::async(std::launch::async, [&]
    {
        pool.drainAndStop([&]
        {
            check(driver.returns[0] == 1, "STREAMOFF before final QBUF");
            driver.stopped = true;
        });
    });
    check(draining.wait_for(20ms) == std::future_status::timeout, "Drain finished while lease held");
    lease.reset();
    draining.get();
    unsigned unused = 0;
    check(driver.stopped && !pool.acquire(0, VideoFrameView{}, unused), "Pool still open after drain");
}
}

int main()
{
    multipleConsumers();
    overflowKeepsLatest();
    stopWakesPoll();
    drainBeforeStop();
    std::cout << "Frame pool tests passed\n";
}
