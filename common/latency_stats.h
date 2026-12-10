#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace vision::perf
{

struct LatencySummary
{
    std::size_t count = 0;
    double min_ms = 0;
    double avg_ms = 0;
    double p50_ms = 0;
    double p95_ms = 0;
    double p99_ms = 0;
    double max_ms = 0;
};

template<std::size_t Capacity = 1024>
class LatencyWindow
{
    static_assert(Capacity > 0);

public:
    void record(std::uint32_t us) noexcept
    {
        samples_[next_] = us;
        next_ = (next_ + 1) % Capacity;
        if (size_ < Capacity)
        {
            ++size_;
        }
        else
        {
            ++overwritten_;
        }
    }

    void reset() noexcept
    {
        next_ = 0;
        size_ = 0;
        overwritten_ = 0;
    }

    std::size_t overwritten() const noexcept { return overwritten_; }
    bool empty() const noexcept { return size_ == 0; }

    LatencySummary computeSummary() const noexcept
    {
        if (size_ == 0)
        {
            return {};
        }
        std::array<std::uint32_t, Capacity> scratch;
        std::copy_n(samples_.begin(), size_, scratch.begin());
        std::sort(scratch.begin(), scratch.begin() + size_);
        std::uint64_t sum = 0;
        for (std::size_t index = 0; index < size_; ++index)
        {
            sum += scratch[index];
        }
        const auto percentile = [&](std::size_t rank)
        {
            return scratch[(size_ * rank + 99) / 100 - 1] / 1000.0;
        };
        return {size_, scratch[0] / 1000.0, static_cast<double>(sum) / size_ / 1000.0,
                percentile(50), percentile(95), percentile(99), scratch[size_ - 1] / 1000.0};
    }

private:
    std::array<std::uint32_t, Capacity> samples_{};
    std::size_t next_ = 0;
    std::size_t size_ = 0;
    std::size_t overwritten_ = 0;
};

}
