#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace vision
{

struct LetterboxInfo
{
    int content_width = 0;
    int content_height = 0;
    int pad_left = 0;
    int pad_top = 0;
    double scale_x = 0.0;
    double scale_y = 0.0;
};

class RgbLetterboxBuffer
{
public:
    static constexpr int width = 640;
    static constexpr int height = 640;
    static constexpr std::size_t bytes = static_cast<std::size_t>(width) * height * 3;
    static constexpr std::uint8_t gray = 114;

    void initialize()
    {
        pixels_.assign(bytes, gray);
        layout_ = {};
    }

    static LetterboxInfo layout(int source_width, int source_height) noexcept
    {
        if (source_width <= 0 || source_height <= 0) { return {}; }
        const double ratio = std::min(static_cast<double>(width) / source_width,
                                      static_cast<double>(height) / source_height);
        const auto even_width = static_cast<int>(std::lround(source_width * ratio)) & ~1;
        const auto even_height = static_cast<int>(std::lround(source_height * ratio)) & ~1;
        const int w = std::clamp(even_width, 2, width);
        const int h = std::clamp(even_height, 2, height);
        return {w, h, ((width - w) / 2) & ~1, ((height - h) / 2) & ~1,
                static_cast<double>(w) / source_width, static_cast<double>(h) / source_height};
    }

    void prepare(const LetterboxInfo& next) noexcept
    {
        if (layout_.content_width != 0 &&
            (layout_.content_width != next.content_width ||
             layout_.content_height != next.content_height ||
             layout_.pad_left != next.pad_left || layout_.pad_top != next.pad_top))
        {
            std::fill(pixels_.begin(), pixels_.end(), gray);
        }
        layout_ = next;
    }

    std::uint8_t* data() noexcept { return pixels_.data(); }
    std::size_t size() const noexcept { return pixels_.size(); }

private:
    std::vector<std::uint8_t> pixels_;
    LetterboxInfo layout_;
};

class RgbLetterboxBuffers
{
public:
    void initialize()
    {
        for (auto& buffer : buffers_) { buffer.initialize(); }
        index_ = 0;
    }

    RgbLetterboxBuffer& next() noexcept
    {
        auto& buffer = buffers_[index_];
        index_ ^= 1;
        return buffer;
    }

private:
    std::array<RgbLetterboxBuffer, 2> buffers_;
    unsigned index_ = 0;
};

} // namespace vision
