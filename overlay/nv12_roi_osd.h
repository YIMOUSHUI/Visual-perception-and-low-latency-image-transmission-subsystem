#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace vision
{

// Normalized camera coordinates, same convention as VISION_ROI_POLYGON.
struct Nv12RoiVertex
{
    double x = 0.0;
    double y = 0.0;
};

// Draw amber polygon border into an OWNED, writable NV12 buffer.
// Must never be invoked on the camera's original V4L2 DMA-BUF.
inline bool drawNv12RoiPolygon(
    std::uint8_t* nv12,
    std::size_t size,
    int width,
    int height,
    int stride,
    const std::vector<Nv12RoiVertex>& vertices)
{
    if (vertices.empty())
    {
        return true;
    }

    if (!nv12 || width <= 0 || height <= 0 ||
        (width & 1) != 0 || (height & 1) != 0 ||
        stride < width || (stride & 1) != 0 ||
        vertices.size() < 3 || vertices.size() > 32)
    {
        return false;
    }

    const auto row_stride = static_cast<std::size_t>(stride);
    const auto h = static_cast<std::size_t>(height);
    if (row_stride > std::numeric_limits<std::size_t>::max() / h)
    {
        return false;
    }
    const std::size_t y_bytes = row_stride * h;
    if (y_bytes > std::numeric_limits<std::size_t>::max() / 3 * 2 ||
        size < y_bytes + y_bytes / 2)
    {
        return false;
    }

    struct PixelPoint
    {
        int x;
        int y;
    };
    std::array<PixelPoint, 32> points;
    std::size_t point_count = 0;

    for (const auto& vertex : vertices)
    {
        if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) ||
            vertex.x < 0.0 || vertex.x > 1.0 ||
            vertex.y < 0.0 || vertex.y > 1.0)
        {
            return false;
        }
        points[point_count++] = {
            static_cast<int>(std::lround(vertex.x * (width - 1))),
            static_cast<int>(std::lround(vertex.y * (height - 1)))
        };
    }

    // Approximate amber in limited-range BT.601 YUV.
    constexpr std::uint8_t kY = 176;
    constexpr std::uint8_t kU = 46;
    constexpr std::uint8_t kV = 173;
    constexpr int kThickness = 4;

    const auto drawStamp = [&](int cx, int cy)
    {
        const int half = kThickness / 2;
        const int x0 = std::max(0, cx - half);
        const int x1 = std::min(width - 1, cx + half - 1);
        const int y0 = std::max(0, cy - half);
        const int y1 = std::min(height - 1, cy + half - 1);

        if (x0 > x1 || y0 > y1)
        {
            return;
        }

        for (int y = y0; y <= y1; ++y)
        {
            auto* row = nv12 + static_cast<std::size_t>(y) * row_stride;
            std::fill(row + x0, row + x1 + 1, kY);
        }

        for (int y = (y0 & ~1); y <= y1; y += 2)
        {
            auto* row = nv12 + y_bytes +
                static_cast<std::size_t>(y / 2) * row_stride;
            for (int x = (x0 & ~1); x <= x1; x += 2)
            {
                row[x] = kU;
                row[x + 1] = kV;
            }
        }
    };

    // Bresenham: rasterize each edge including the closing edge.
    for (std::size_t i = 0; i < point_count; ++i)
    {
        int x0 = points[i].x;
        int y0 = points[i].y;
        const int x1 = points[(i + 1) % point_count].x;
        const int y1 = points[(i + 1) % point_count].y;

        const int dx = std::abs(x1 - x0);
        const int dy = -std::abs(y1 - y0);
        const int sx = (x0 < x1) ? 1 : -1;
        const int sy = (y0 < y1) ? 1 : -1;
        int error = dx + dy;

        while (true)
        {
            drawStamp(x0, y0);
            if (x0 == x1 && y0 == y1)
            {
                break;
            }
            const int twice_error = 2 * error;
            if (twice_error >= dy)
            {
                error += dy;
                x0 += sx;
            }
            if (twice_error <= dx)
            {
                error += dx;
                y0 += sy;
            }
        }
    }

    return true;
}

} // namespace vision
