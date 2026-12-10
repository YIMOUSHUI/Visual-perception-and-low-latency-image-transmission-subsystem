
#pragma once

#include <cstddef>
#include <cstdint>

// V4L2已出队视频帧的非拥有型视图。
//
// 生命周期：
// 只可在同步回调内借用，或在持有对应 V4L2FrameLease 时使用。
// data 和 dma_buf_fd 不归本对象所有，跨线程交接应传递租约。
struct VideoFrameView
{
    const std::uint8_t* data = nullptr;
    // 从data开始可用的字节数（V4L2 bytesused减去data_offset）。
    std::size_t size = 0;

    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t stride = 0;
    std::uint32_t pixel_format = 0;

    std::uint32_t sequence = 0;
    std::uint32_t buffer_index = 0;

    std::int64_t timestamp_us = 0;
    std::uint32_t timestamp_flags = 0;

    // -1表示当前帧没有可共享的DMA-BUF。
    // 不拥有FD，不负责close()。
    int dma_buf_fd = -1;

    // 导出的V4L2内存平面容量。
    std::size_t dma_buf_capacity = 0;

    // 图像有效载荷相对DMA-BUF起始位置的偏移。
    std::size_t dma_buf_offset = 0;

    // 同一个采集缓冲池的帧共享此ID。0表示导入引用不可缓存。
    std::uint64_t dma_buf_pool_id = 0;
};
