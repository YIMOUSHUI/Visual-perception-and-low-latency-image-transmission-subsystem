#include "overlay/nv12_roi_osd.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <vector>

int main()
{
    constexpr int kWidth = 64;
    constexpr int kHeight = 48;
    constexpr int kStride = 64;
    constexpr std::size_t kBytes = kStride * kHeight * 3 / 2;
    constexpr std::size_t kGuard = 64;

    std::vector<std::uint8_t> guarded(kBytes + 2 * kGuard, 0xa7);
    auto* buffer = guarded.data() + kGuard;
    std::fill(buffer, buffer + kBytes, static_cast<std::uint8_t>(110));

    const std::vector<vision::Nv12RoiVertex> roi{
        {0.25, 0.25}, {0.75, 0.25}, {0.75, 0.75}, {0.25, 0.75}
    };

    if (!vision::drawNv12RoiPolygon(buffer, kBytes, kWidth, kHeight, kStride, roi))
    {
        std::cerr << "FAIL: valid polygon" << '\n';
        return 1;
    }
    if (std::any_of(guarded.begin(), guarded.begin() + kGuard,
                    [](std::uint8_t value) { return value != 0xa7; }) ||
        std::any_of(guarded.end() - kGuard, guarded.end(),
                    [](std::uint8_t value) { return value != 0xa7; }))
    {
        std::cerr << "FAIL: guard bytes overwritten" << '\n';
        return 1;
    }

    // Middle of upper border should be amber; screen center stays untouched.
    const int upper_y = static_cast<int>(0.25 * (kHeight - 1) + 0.5);
    const int top_x = static_cast<int>(0.5 * (kWidth - 1) + 0.5);
    if (buffer[upper_y * kStride + top_x] != 176 ||
        buffer[24 * kStride + 32] != 110)
    {
        std::cerr << "FAIL: border or image interior" << '\n';
        return 1;
    }

    if (vision::drawNv12RoiPolygon(buffer, kBytes - 1, kWidth, kHeight, kStride, roi))
    {
        std::cerr << "FAIL: truncated buffer accepted" << '\n';
        return 1;
    }

    const std::vector<vision::Nv12RoiVertex> invalid{
        {0.25, 0.25}, {1.2, 0.25}, {0.25, 0.75}
    };
    if (vision::drawNv12RoiPolygon(buffer, kBytes, kWidth, kHeight, kStride, invalid))
    {
        std::cerr << "FAIL: invalid coordinate accepted" << '\n';
        return 1;
    }

    if (!vision::drawNv12RoiPolygon(buffer, kBytes, kWidth, kHeight,
                                    kStride, {}))
    {
        std::cerr << "FAIL: disabled ROI" << '\n';
        return 1;
    }

    std::cout << "P5.3.4 ROI OSD ALL TESTS PASSED" << '\n';
    return 0;
}
