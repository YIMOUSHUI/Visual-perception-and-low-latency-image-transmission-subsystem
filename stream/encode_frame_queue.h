#pragma once

#include "camera/v4l2_frame_pool.h"
#include "camera/frame_consumer_budget.h"
#include "common/pi_mutex.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>

namespace vision
{

// One capture producer and one encoder. The mutex covers only slot ownership.
class EncodeFrameQueue
{
public:
    static constexpr unsigned kMaxEncodeQueueDepth = 2;
    using Clock = std::chrono::steady_clock;
    struct Item
    {
        V4L2FrameLease lease;
        Clock::time_point enqueued;
    };

    std::uint64_t open(unsigned driver_buffers, bool with_ai = false) noexcept
    {
        std::lock_guard<PiMutex> lock(mutex_);
        budget_ = frameConsumerBudget(driver_buffers, with_ai).encode;
        if (budget_ == 0) { return 0; }
        active_ = false;
        open_ = true;
        if (++generation_ == 0) { ++generation_; }
        return generation_;
    }

    unsigned push(const V4L2FrameLease& lease, Clock::time_point enqueued,
                  std::uint64_t generation) noexcept
    {
        V4L2FrameLease evicted;
        unsigned dropped = 0;
        {
            std::lock_guard<PiMutex> lock(mutex_);
            if (!open_ || generation != generation_) { return 0; }
            const auto limit = std::min(kMaxEncodeQueueDepth, budget_ - static_cast<unsigned>(active_));
            if (limit == 0) { return 1; }
            if (count_ == limit)
            {
                evicted = std::move(slots_[head_].lease);
                head_ = (head_ + 1) % kMaxEncodeQueueDepth;
                --count_;
                dropped = 1;
            }
            slots_[(head_ + count_) % kMaxEncodeQueueDepth] = {lease.retain(), enqueued};
            ++count_;
        }
        evicted.reset(); // QBUF must not hold the queue mutex.
        available_.notify_one();
        return dropped;
    }

    // The caller finishes the previous item before taking another one.
    bool pop(Item& item)
    {
        std::unique_lock<PiMutex> lock(mutex_);
        available_.wait(lock, [this] { return !open_ || count_ != 0; });
        if (!open_) { return false; }
        item = std::move(slots_[head_]);
        head_ = (head_ + 1) % kMaxEncodeQueueDepth;
        --count_;
        active_ = true;
        return true;
    }

    void finish(Item& item) noexcept
    {
        item.lease.reset();
        std::lock_guard<PiMutex> lock(mutex_);
        active_ = false;
    }

    void close() noexcept
    {
        std::array<Item, kMaxEncodeQueueDepth> pending;
        {
            std::lock_guard<PiMutex> lock(mutex_);
            open_ = false;
            pending.swap(slots_);
            head_ = count_ = 0;
        }
        available_.notify_all();
    }

private:
    PiMutex mutex_;
    PiCondVar available_;
    std::array<Item, kMaxEncodeQueueDepth> slots_{};
    unsigned head_ = 0;
    unsigned count_ = 0;
    unsigned budget_ = 0;
    std::uint64_t generation_ = 0;
    bool open_ = false;
    bool active_ = false;
};

} // namespace vision
