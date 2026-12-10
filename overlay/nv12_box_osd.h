
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace vision
{

struct Nv12Box
{
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
};

// 只允许修改独立、可写的NV12缓冲区。
// 不允许直接对V4L2原始DMA-BUF调用。
inline bool drawNv12Boxes(
    std::uint8_t* nv12,
    std::size_t size,
    int width,
    int height,
    int stride,
    const std::vector<Nv12Box>& boxes)
{
    if (nv12 == nullptr || width <= 0 || height <= 0 ||
        (width & 1) != 0 || (height & 1) != 0 ||
        stride < width || (stride & 1) != 0)
    {
        return false;
    }

    const auto row_stride =
        static_cast<std::size_t>(stride);

    const auto image_height =
        static_cast<std::size_t>(height);

    if (row_stride > SIZE_MAX / image_height)
    {
        return false;
    }

    const auto y_size = row_stride * image_height;

    if (y_size > SIZE_MAX / 3 * 2 ||
        size < y_size + y_size / 2)
    {
        return false;
    }

    // 绿色在BT.601有限范围YUV中的近似值。
    constexpr std::uint8_t green_y = 145;
    constexpr std::uint8_t green_u = 54;
    constexpr std::uint8_t green_v = 34;

    constexpr int line_width = 4;

    const auto fillRect =
        [&](int left, int top, int right, int bottom)
    {
        if (right < left || bottom < top)
        {
            return;
        }

        left = std::clamp(left, 0, width - 1);
        right = std::clamp(right, 0, width - 1);

        top = std::clamp(top, 0, height - 1);
        bottom = std::clamp(bottom, 0, height - 1);

        // 修改Y平面
        for (int y = top; y <= bottom; ++y)
        {
            auto* row = nv12 +
                static_cast<std::size_t>(y) * row_stride;

            std::fill(
                row + left,
                row + right + 1,
                green_y
            );
        }

        // 修改UV平面。
        // NV12每个2x2区域共用一个UV颜色分量。
        for (int y = (top & ~1); y <= bottom; y += 2)
        {
            auto* uv = nv12 + y_size +
                static_cast<std::size_t>(y / 2) * row_stride;

            for (int x = (left & ~1); x <= right; x += 2)
            {
                uv[x] = green_u;
                uv[x + 1] = green_v;
            }
        }
    };

    for (const auto& box : boxes)
    {
        if (box.right <= box.left ||
            box.bottom <= box.top ||
            box.right < 0 || box.bottom < 0 ||
            box.left >= width || box.top >= height)
        {
            continue;
        }

        const int left =
            std::clamp(box.left, 0, width - 1);

        const int right =
            std::clamp(box.right, 0, width - 1);

        const int top =
            std::clamp(box.top, 0, height - 1);

        const int bottom =
            std::clamp(box.bottom, 0, height - 1);

        const int top_end =
            std::min(bottom, top + line_width - 1);

        const int bottom_start =
            std::max(top, bottom - line_width + 1);

        const int left_end =
            std::min(right, left + line_width - 1);

        const int right_start =
            std::max(left, right - line_width + 1);

        // 绘制矩形四条边
        fillRect(left, top, right, top_end);
        fillRect(left, bottom_start, right, bottom);
        fillRect(left, top, left_end, bottom);
        fillRect(right_start, top, right, bottom);
    }

    return true;
}

} // namespace vision
