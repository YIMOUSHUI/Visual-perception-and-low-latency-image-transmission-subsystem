#pragma once

#include <cstdint>
#include <optional>

namespace vision
{

// The advertised RTP timestamp belongs to the first accepted datagram.
class RtpStartClock
{
public:
    explicit RtpStartClock(std::uint32_t initial) noexcept : initial_(initial) {}

    std::uint32_t timestamp(std::uint64_t capture_us) const noexcept
    {
        const auto elapsed = origin_ && capture_us >= *origin_ ? capture_us - *origin_ : 0;
        return initial_ + static_cast<std::uint32_t>(elapsed * 90 / 1000);
    }

    bool accept(std::uint64_t capture_us) noexcept
    {
        if (origin_) { return false; }
        origin_ = capture_us;
        return true;
    }

private:
    std::uint32_t initial_;
    std::optional<std::uint64_t> origin_;
};

} // namespace vision
