#pragma once

#include <algorithm>

namespace vision
{

struct FrameConsumerBudget
{
    unsigned encode;
    unsigned ai;
};

constexpr FrameConsumerBudget frameConsumerBudget(unsigned driver_buffers, bool with_ai = true) noexcept
{
    // Two buffers for the driver and one for the capture producer.
    const auto available = driver_buffers >= 4 ? driver_buffers - 3 : 0;
    const auto ai = with_ai ? std::min(2u, available / 2) : 0;
    return {std::min(3u, available - ai), ai};
}

} // namespace vision
