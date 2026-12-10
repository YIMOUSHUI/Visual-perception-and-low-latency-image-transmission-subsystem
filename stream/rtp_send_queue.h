#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <vector>

#include <cerrno>
#include <poll.h>
#include <sys/eventfd.h>
#include <unistd.h>

namespace vision
{

struct EncodedPacketItem
{
    std::vector<std::uint8_t> h264;
    std::uint64_t capture_timestamp_us = 0;
    std::uint64_t enqueue_mono_us = 0;
    std::uint32_t session_gen = 0;
    bool is_idr = false;
};

class RtpSendQueue final
{
public:
    static constexpr std::size_t capacity = 8;
    using Clock = std::chrono::steady_clock;

    struct PushResult
    {
        std::size_t depth = 0;
        std::size_t dropped = 0;
    };

    RtpSendQueue() = default;
    ~RtpSendQueue() { if (event_ >= 0) { ::close(event_); } }
    RtpSendQueue(const RtpSendQueue&) = delete;
    RtpSendQueue& operator=(const RtpSendQueue&) = delete;

    std::uint32_t start(std::size_t reserve_bytes)
    {
        if (event_ < 0) { event_ = ::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK); }
        if (event_ < 0) { return 0; }
        drain();
        for (auto& slot : slots_)
        {
            slot.h264.clear();
            slot.h264.reserve(reserve_bytes);
        }
        drop_until_next_idr_ = false;
        auto next = generation_.load(std::memory_order_relaxed) + 1;
        if (next == 0) { ++next; }
        generation_.store(next, std::memory_order_relaxed);
        state_.store(0, std::memory_order_release);
        return next;
    }

    bool isCurrent(std::uint32_t generation) const noexcept
    {
        return !(state_.load(std::memory_order_acquire) & closed) &&
            generation_.load(std::memory_order_relaxed) == generation;
    }

    void clear() noexcept
    {
        for (auto& slot : slots_) { slot.h264.clear(); }
    }

    PushResult push(EncodedPacketItem& item) noexcept
    {
        auto state = state_.load(std::memory_order_acquire);
        if ((state & closed) || item.session_gen != generation_.load(std::memory_order_relaxed))
        {
            return {};
        }
        const auto initial_depth = depth(state);
        if (item.h264.empty() || (!item.is_idr && (drop_until_next_idr_ || initial_depth == capacity)))
        {
            drop_until_next_idr_ = true;
            return {initial_depth, 1};
        }
        if (item.is_idr) { drop_until_next_idr_ = false; }

        const auto slot_code = freeSlot(state);
        auto& slot = slots_[slot_code - 1];
        slot.capture_timestamp_us = item.capture_timestamp_us;
        slot.enqueue_mono_us = item.enqueue_mono_us;
        slot.session_gen = item.session_gen;
        slot.is_idr = item.is_idr;
        slot.h264.swap(item.h264);
        while (!(state & closed))
        {
            const auto queued = depth(state);
            const auto keep = queued == capacity ? 0 : queued;
            const auto pending = keep == 0 ? 0 : state & pending_mask;
            const auto next = (state & reader_mask) | pending |
                (slot_code << (keep * slot_bits));
            if (state_.compare_exchange_strong(state, next, std::memory_order_acq_rel,
                                               std::memory_order_acquire))
            {
                if (queued == 0) { notify(); }
                return {keep + 1, queued - keep};
            }
        }
        slot.h264.swap(item.h264);
        return {};
    }

    bool pop(EncodedPacketItem& item, std::uint32_t generation) noexcept
    {
        auto state = state_.load(std::memory_order_acquire);
        while (!(state & closed) && (state & pending_mask) &&
               generation == generation_.load(std::memory_order_relaxed))
        {
            const auto code = state & slot_mask;
            const auto next = ((state & pending_mask) >> slot_bits) | (code << reader_shift);
            if (state_.compare_exchange_strong(state, next, std::memory_order_acq_rel,
                                               std::memory_order_acquire))
            {
                auto& slot = slots_[code - 1];
                item.capture_timestamp_us = slot.capture_timestamp_us;
                item.enqueue_mono_us = slot.enqueue_mono_us;
                item.session_gen = slot.session_gen;
                item.is_idr = slot.is_idr;
                item.h264.swap(slot.h264);
                state_.fetch_and(~reader_mask, std::memory_order_acq_rel);
                return item.session_gen == generation && isCurrent(generation);
            }
        }
        return false;
    }

    void close() noexcept
    {
        state_.exchange(closed, std::memory_order_acq_rel);
        if (event_ >= 0) { notify(); }
    }

    bool wait(std::uint32_t generation) noexcept
    {
        while (isCurrent(generation))
        {
            if (state_.load(std::memory_order_acquire) & pending_mask) { return true; }
            pollfd fd{event_, POLLIN, 0};
            const auto result = ::poll(&fd, 1, -1);
            if (result < 0 && errno != EINTR) { return false; }
            if (result > 0) { drain(); }
        }
        return false;
    }

    bool waitUntil(std::uint32_t generation, Clock::time_point deadline) noexcept
    {
        while (isCurrent(generation))
        {
            const auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(
                deadline - Clock::now()).count();
            if (remaining <= 0) { return true; }
            const timespec timeout{static_cast<time_t>(remaining / 1000000000),
                                   static_cast<long>(remaining % 1000000000)};
            pollfd fd{event_, POLLIN, 0};
            const auto result = ::ppoll(&fd, 1, &timeout, nullptr);
            if (result < 0 && errno != EINTR) { return false; }
            if (result > 0) { drain(); }
        }
        return false;
    }

private:
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
    static constexpr std::size_t slot_count = capacity + 2;
    static constexpr unsigned slot_bits = 4;
    static constexpr unsigned reader_shift = capacity * slot_bits;
    static constexpr std::uint64_t slot_mask = 15;
    static constexpr std::uint64_t pending_mask = (std::uint64_t{1} << reader_shift) - 1;
    static constexpr std::uint64_t reader_mask = slot_mask << reader_shift;
    static constexpr std::uint64_t closed = std::uint64_t{1} << (reader_shift + slot_bits);

    static std::size_t depth(std::uint64_t state) noexcept
    {
        std::size_t count = 0;
        for (auto pending = state & pending_mask; pending; pending >>= slot_bits) { ++count; }
        return count;
    }

    static std::uint64_t freeSlot(std::uint64_t state) noexcept
    {
        unsigned used = 0;
        for (auto codes = state & (reader_mask | pending_mask); codes; codes >>= slot_bits)
        {
            used |= 1U << (codes & slot_mask);
        }
        std::uint64_t code = 1;
        while (used & (1U << code)) { ++code; }
        return code;
    }

    void notify() noexcept
    {
        const std::uint64_t token = 1;
        while (::write(event_, &token, sizeof(token)) < 0 && errno == EINTR) {}
    }

    void drain() noexcept
    {
        std::uint64_t token;
        while (::read(event_, &token, sizeof(token)) < 0 && errno == EINTR) {}
    }

    std::array<EncodedPacketItem, slot_count> slots_{};
    std::atomic<std::uint64_t> state_{closed};
    std::atomic<std::uint32_t> generation_{0};
    bool drop_until_next_idr_ = false;
    int event_ = -1;
};

}
