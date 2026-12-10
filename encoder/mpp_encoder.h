
#pragma once

#include "camera/video_frame.h"
#include "overlay/nv12_box_osd.h"
#include "overlay/nv12_roi_osd.h"
#include "stream/h264_annexb.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <mpp_buffer.h>
#include <rk_mpi.h>
#include <vector>

struct EncoderIdrConfig
{
    int min_i_prop = 10;
    int max_i_prop = 11;
    int qp_min_i = 22;
    int qp_max_i = 46;
};

struct EncoderConfig
{
    int width = 1920;
    int height = 1080;

    int hor_stride = 1920;
    // 线性 NV12 的 UV 紧跟 height 行 Y。
    int ver_stride = 1080;

    int fps = 60;
    int bitrate = 8000000;
    int gop = 60;
    EncoderIdrConfig idr{};
};

struct EncoderInputStats
{
    std::uint64_t dma_buf_frames = 0;
    std::uint64_t copied_frames = 0;
};

// RK3576 MPP H.264硬件编码器。
// 支持CPU输入和外部DMA-BUF输入两种路径。
class MppEncoder final
{
public:
    MppEncoder() = default;
    ~MppEncoder();

    MppEncoder(const MppEncoder&) = delete;
    MppEncoder& operator=(const MppEncoder&) = delete;

    bool initialize(const EncoderConfig& config = EncoderConfig{});
    bool requestIdr() noexcept;

    bool encodeFrame(
        const VideoFrameView& frame,
        std::vector<std::uint8_t>& output,
        const std::vector<vision::Nv12Box>& boxes = {},
        const std::vector<vision::Nv12RoiVertex>& roi_vertices = {},
        bool* is_idr = nullptr,
        std::size_t max_output_bytes = 0,
        vision::H264Bytes sei_annexb = {}, bool require_dma = false);
    
    EncoderInputStats inputStats() const noexcept { return input_stats_; }
    void close() noexcept;

private:
    bool configureEncoder(const EncoderConfig& config);
    bool allocateCopyBuffer();
    void releaseImportedBuffers() noexcept;

    // MPP硬件编码器上下文和操作接口。
    MppCtx ctx_ = nullptr;
    MppApi* mpi_ = nullptr;

    bool initialized_ = false;
    EncoderConfig config_{};
    EncoderInputStats input_stats_{};
    std::size_t input_size_ = 0;
    std::size_t copy_capacity_ = 0;

    // MPP内部Buffer组。
    MppBufferGroup buffer_group_ = nullptr;

    // CPU复制模式使用的输入Buffer。
    // 保留用于兼容原有NV12离线编码测试。
    MppBuffer input_buffer_ = nullptr;

    // 缓存外部DMA-BUF对应的MPP Buffer。
    // 每个采集池独立缓存，空条目记录导入失败的FD。
    std::uint64_t imported_pool_id_ = 0;
    struct ImportedBuffer { int fd = -1; MppBuffer buffer = nullptr; };
    std::array<ImportedBuffer, 32> imported_buffers_{};

    bool header_written_ = false;
    std::array<std::uint8_t, 4096> header_storage_{};
    std::size_t header_size_ = 0;
};
