#pragma once

#include "camera/frame_consumer_budget.h"
#include "camera/v4l2_frame_pool.h"
#include "common/pi_mutex.h"

#include <chrono>
#include <mutex>
#include <utility>

namespace vision
{

class AiFrameSlot
{
public:
    using Clock = std::chrono::steady_clock;
    struct Item
    {
        V4L2FrameLease lease;
        Clock::time_point submitted_at;
    };
    enum class Submit { Closed, BudgetSkipped, Queued, Replaced };

    void open() noexcept
    {
        std::lock_guard<PiMutex> lock(mutex_);
        closed_ = false;
        preprocessing_ = false;
    }

    Submit push(V4L2FrameLease lease) noexcept
    {
        const auto budget = frameConsumerBudget(lease.poolSize()).ai;
        V4L2FrameLease old_lease;
        {
            std::lock_guard<PiMutex> lock(mutex_);
            if (closed_) { return Submit::Closed; }
            if (budget <= static_cast<unsigned>(preprocessing_)) { return Submit::BudgetSkipped; }
            old_lease = std::move(pending_.lease);
            pending_ = {std::move(lease), Clock::now()};
        }
        const bool replaced = static_cast<bool>(old_lease);
        old_lease.reset();
        ready_.notify_one();
        return replaced ? Submit::Replaced : Submit::Queued;
    }

    bool pop(Item& item, Clock::time_point& dequeued_at)
    {
        std::unique_lock<PiMutex> lock(mutex_);
        ready_.wait(lock, [this] { return closed_ || pending_.lease; });
        if (closed_) { return false; }
        preprocessing_ = true;
        item = std::move(pending_);
        dequeued_at = Clock::now();
        return true;
    }

    // Owns the release boundary for both successful and failed preprocessing.
    // Any result of prepare must describe only the RGB output or copied metadata.
    template <typename Preprocess>
    auto preprocess(Item& item, Preprocess&& prepare) noexcept
    {
        static_assert(noexcept(prepare(item.lease.view())));
        const auto result = prepare(item.lease.view());
        item.lease.reset();
        {
            std::lock_guard<PiMutex> lock(mutex_);
            preprocessing_ = false;
        }
        return result;
    }

    void close() noexcept
    {
        V4L2FrameLease leftover;
        {
            std::lock_guard<PiMutex> lock(mutex_);
            closed_ = true;
            leftover = std::move(pending_.lease);
        }
        leftover.reset();
        ready_.notify_all();
    }

private:
    PiMutex mutex_;
    PiCondVar ready_;
    Item pending_;
    bool closed_ = true;
    bool preprocessing_ = false;
};

} // namespace vision
