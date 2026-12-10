#pragma once

#include "camera/video_frame.h"
#include "common/pi_mutex.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <utility>

namespace vision
{

class V4L2FramePool;

// The capture owner outlives all leases. View data is valid while a lease is held.
class V4L2FrameLease
{
public:
    V4L2FrameLease() = default;
    ~V4L2FrameLease() { reset(); }
    V4L2FrameLease(const V4L2FrameLease& other) noexcept;
    V4L2FrameLease& operator=(const V4L2FrameLease& other) noexcept;
    V4L2FrameLease(V4L2FrameLease&& other) noexcept
        : pool_(std::exchange(other.pool_, nullptr)), index_(other.index_) {}
    V4L2FrameLease& operator=(V4L2FrameLease&& other) noexcept;

    explicit operator bool() const noexcept { return pool_ != nullptr; }
    V4L2FrameLease retain() const noexcept { return *this; }
    const VideoFrameView& view() const noexcept;
    unsigned poolSize() const noexcept;
    void reset() noexcept;

private:
    friend class V4L2FramePool;
    V4L2FrameLease(V4L2FramePool* pool, unsigned index) noexcept
        : pool_(pool), index_(index) {}
    V4L2FramePool* pool_ = nullptr;
    unsigned index_ = 0;
};

class V4L2FramePool
{
public:
    using Requeue = bool (*)(void*, unsigned) noexcept;

    V4L2FramePool(unsigned count, void* owner, Requeue requeue)
        : slots_(std::make_unique<Slot[]>(count)), count_(count), owner_(owner), requeue_(requeue) {}

    // STREAMON succeeded. Called before entering the sole DQBUF loop.
    void start() noexcept
    {
        std::lock_guard<PiMutex> lock(mutex_);
        failed_.store(false, std::memory_order_relaxed);
        streaming_ = true;
    }

    V4L2FrameLease acquire(unsigned index, const VideoFrameView& frame,
                           unsigned& in_flight) noexcept
    {
        std::lock_guard<PiMutex> lock(mutex_);
        if (!streaming_ || index >= count_ || slots_[index].leased)
        {
            return {};
        }
        slots_[index].frame = frame;
        slots_[index].leased = true;
        slots_[index].refs.store(1, std::memory_order_relaxed);
        in_flight = ++in_flight_;
        return V4L2FrameLease(this, index);
    }

    // Join the DQBUF producer before calling this. Consumers may still release
    // while this waits. The lock serializes the last QBUF with STREAMOFF.
    template <typename StreamOff>
    void drainAndStop(StreamOff&& stream_off) noexcept
    {
        std::unique_lock<PiMutex> lock(mutex_);
        drained_.wait(lock, [this] { return in_flight_ == 0; });
        if (streaming_)
        {
            streaming_ = false;
            stream_off();
        }
    }

    bool failed() const noexcept { return failed_.load(std::memory_order_acquire); }

private:
    friend class V4L2FrameLease;
    struct Slot
    {
        std::atomic<int> refs{0};
        bool leased = false; // Under mutex_, including the last QBUF.
        VideoFrameView frame{};
    };
    static_assert(std::atomic<int>::is_always_lock_free);

    void release(unsigned index) noexcept
    {
        if (slots_[index].refs.fetch_sub(1, std::memory_order_acq_rel) != 1) { return; }
        std::lock_guard<PiMutex> lock(mutex_);
        if (streaming_ && !requeue_(owner_, index)) { failed_.store(true, std::memory_order_release); }
        slots_[index].leased = false;
        if (--in_flight_ == 0) { drained_.notify_all(); }
    }

    std::unique_ptr<Slot[]> slots_;
    const unsigned count_;
    void* const owner_;
    const Requeue requeue_;
    PiMutex mutex_;
    PiCondVar drained_;
    unsigned in_flight_ = 0;
    bool streaming_ = false;
    std::atomic<bool> failed_{false};
};

inline V4L2FrameLease::V4L2FrameLease(const V4L2FrameLease& other) noexcept
    : pool_(other.pool_), index_(other.index_)
{
    if (pool_) { pool_->slots_[index_].refs.fetch_add(1, std::memory_order_relaxed); }
}

inline V4L2FrameLease& V4L2FrameLease::operator=(const V4L2FrameLease& other) noexcept
{
    V4L2FrameLease copy(other);
    return *this = std::move(copy);
}

inline V4L2FrameLease& V4L2FrameLease::operator=(V4L2FrameLease&& other) noexcept
{
    if (this != &other)
    {
        reset();
        pool_ = std::exchange(other.pool_, nullptr);
        index_ = other.index_;
    }
    return *this;
}

inline const VideoFrameView& V4L2FrameLease::view() const noexcept
{
    return pool_->slots_[index_].frame;
}

inline unsigned V4L2FrameLease::poolSize() const noexcept
{
    return pool_ ? pool_->count_ : 0;
}

inline void V4L2FrameLease::reset() noexcept
{
    if (auto* pool = std::exchange(pool_, nullptr)) { pool->release(index_); }
}

} // namespace vision
