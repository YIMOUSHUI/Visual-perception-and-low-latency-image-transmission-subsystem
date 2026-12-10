#include "ai/rga_preprocessor.h"

#include <climits>
#include <cstdio>
#include <cstring>
#include <linux/videodev2.h>

#include <im2d.h>

namespace vision
{
namespace
{

std::uint64_t requiredNv12Bytes(const VideoFrameView& frame) noexcept
{
    if (frame.pixel_format != V4L2_PIX_FMT_NV12 ||
        frame.width == 0 || frame.height == 0 ||
        frame.width % 2 != 0 || frame.height % 2 != 0 ||
        frame.height > INT_MAX || frame.stride > INT_MAX ||
        frame.stride < frame.width || frame.stride % 2 != 0)
    {
        return 0;
    }
    const auto bytes = static_cast<std::uint64_t>(frame.stride) * frame.height * 3 / 2;
    return frame.size >= bytes ? bytes : 0;
}

} // namespace

RgaInputPath RgaPreprocessor::processNV12(const VideoFrameView& frame, RgbLetterboxBuffer& rgb,
                                         LetterboxInfo& letterbox) const noexcept
{
    letterbox = {};
    const auto bytes = requiredNv12Bytes(frame);
    if (!bytes || rgb.size() != RgbLetterboxBuffer::bytes) { return RgaInputPath::Failed; }
    letterbox = RgbLetterboxBuffer::layout(static_cast<int>(frame.width), static_cast<int>(frame.height));
    rgb.prepare(letterbox);
    return convert(frame, rgb.data(), letterbox, bytes);
}

RgaInputPath RgaPreprocessor::convert(const VideoFrameView& frame, std::uint8_t* rgb,
                                      const LetterboxInfo& layout, std::uint64_t required_bytes) const noexcept
{
    const auto width = static_cast<int>(frame.width);
    const auto height = static_cast<int>(frame.height);
    const auto stride = static_cast<int>(frame.stride);
    constexpr auto rgb_width = RgbLetterboxBuffer::width;
    constexpr auto rgb_height = RgbLetterboxBuffer::height;
    const auto destination = wrapbuffer_virtualaddr(rgb, rgb_width, rgb_height, RK_FORMAT_RGB_888,
                                                    rgb_width, rgb_height);
    const im_rect src_rect{0, 0, width, height};
    const im_rect dst_rect{layout.pad_left, layout.pad_top, layout.content_width, layout.content_height};
    const auto process = [&](rga_buffer_t source)
    {
        // IM_SYNC keeps the frame leased until RGA has stopped reading it.
        return improcess(source, destination, {}, src_rect, dst_rect, {}, IM_SYNC);
    };

    const bool dma_eligible = frame.dma_buf_fd >= 0 && frame.dma_buf_offset == 0 &&
        frame.dma_buf_capacity >= required_bytes && stride % 16 == 0;
    IM_STATUS dma_status = IM_STATUS_INVALID_PARAM;
    if (dma_eligible)
    {
        const auto source = wrapbuffer_fd(frame.dma_buf_fd, width, height, RK_FORMAT_YCbCr_420_SP,
                                          stride, height);
        dma_status = process(source);
        if (dma_status > 0) { return RgaInputPath::DmaBuf; }
    }
    if (!frame.data) { return RgaInputPath::Failed; }
    if (!fallback_warned_)
    {
        fallback_warned_ = true;
        if (dma_eligible)
        {
            std::fprintf(stderr, "[AI] RGA DMA-BUF failed (%d); trying mapped NV12\n", int(dma_status));
        }
        else
        {
            std::fputs("[AI] RGA DMA-BUF unavailable or incompatible; using mapped NV12\n", stderr);
        }
    }
    const auto source = wrapbuffer_virtualaddr(const_cast<std::uint8_t*>(frame.data), width, height,
                                              RK_FORMAT_YCbCr_420_SP, stride, height);
    return process(source) > 0 ? RgaInputPath::VirtualAddrFallback : RgaInputPath::Failed;
}

bool RgaPreprocessor::processNV12(const std::uint8_t* nv12, std::size_t bytes,
                                 int width, int height, int stride,
                                 std::vector<std::uint8_t>& rgb, LetterboxInfo& letterbox,
                                 std::string& error) const
{
    error.clear();
    letterbox = {};
    if (!nv12 || width <= 0 || height <= 0 || stride <= 0)
    {
        error = "Invalid NV12 source or dimensions";
        return false;
    }
    VideoFrameView frame{};
    frame.data = nv12;
    frame.size = bytes;
    frame.width = static_cast<std::uint32_t>(width);
    frame.height = static_cast<std::uint32_t>(height);
    frame.stride = static_cast<std::uint32_t>(stride);
    frame.pixel_format = V4L2_PIX_FMT_NV12;
    const auto required_bytes = requiredNv12Bytes(frame);
    if (!required_bytes)
    {
        error = "Invalid NV12 stride or payload size";
        return false;
    }
    letterbox = RgbLetterboxBuffer::layout(width, height);
    rgb.assign(RgbLetterboxBuffer::bytes, RgbLetterboxBuffer::gray);
    if (convert(frame, rgb.data(), letterbox, required_bytes) == RgaInputPath::Failed)
    {
        error = "RGA improcess failed";
        return false;
    }
    return true;
}

} // namespace vision
