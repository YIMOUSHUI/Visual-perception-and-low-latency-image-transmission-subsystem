
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>   // std::vector，管理多个Buffer
#include <functional>             // std::function，用于定义帧回调
#include "camera/v4l2_frame_pool.h"

namespace vision::perf { class Session; }

class V4L2Capture final {
public:
    // 帧处理回调：
    // true表示当前帧处理成功；false表示处理失败，应停止采集。
    // VideoFrameView只在本次回调执行期间有效。
    using FrameCallback = std::function<bool(const VideoFrameView&)>;
    using LeaseCallback = std::function<bool(const vision::V4L2FrameLease&)>;

    explicit V4L2Capture(std::string device_path);
    ~V4L2Capture();

    V4L2Capture(const V4L2Capture&) = delete;
    V4L2Capture& operator=(const V4L2Capture&) = delete;

    // 请求导出DMA-BUF，导出失败的Buffer仍可通过MMAP读取。
    bool initialize(bool export_dma_buffers = false, unsigned requested_buffers = 8);

    std::uint32_t width() const noexcept { return width_; }
    std::uint32_t height() const noexcept { return height_; }
    std::uint32_t stride() const noexcept { return stride_; }
    unsigned bufferCount() const noexcept { return static_cast<unsigned>(buffers_.size()); }

    // 连续采集指定数量的视频帧。
    // 每取到一个有效帧，同步调用on_frame处理。
    // 回调成功后将Buffer重新QBUF，回调失败时停止视频流。
    bool captureFrames(
        unsigned int frame_count,
        const FrameCallback& on_frame,
        vision::perf::Session* profile = nullptr
    );

    // Leaves STREAMON and mappings live after the producer returns. The owner
    // must stop the consumers, then call close() from outside the producer.
    bool captureLeases(unsigned frame_count, const LeaseCallback& on_frame,
                       vision::perf::Session* profile, int stop_fd);

    void close() noexcept;

private:
    
    // 保存一个V4L2内存平面的映射信息
    struct PlaneMapping
    {
        void* address = nullptr;
        std::size_t length = 0;
        int dma_buf_fd = -1;
    };
    // 一个V4L2 Buffer可能包含多个内存平面
    struct BufferMapping {
        std::vector<PlaneMapping> planes;
    };

    bool queryCapabilities();
    bool configureFormat();
    bool queryFormat();

    // 向V4L2驱动申请Buffer，并映射到用户空间
    bool allocateBuffers(unsigned int requested_count, bool export_dma_buffers);

    // 将指定Buffer交还给V4L2驱动，允许驱动重新填充视频数据
    bool queueBuffer(unsigned int index);

    // 首先将全部Buffer入队，然后启动V4L2流式采集
    bool startStreaming();

    // 停止视频流，驱动会清空Buffer队列
    void stopStreaming() noexcept;

    // 解除所有映射，并释放驱动管理的Buffer
    void releaseBuffers() noexcept;

    static int ioctlRetry(
        int fd,
        unsigned long request,
        void* arg
    );

    std::string device_path_;
    int fd_ = -1;

    // 当前图像格式要求的内存平面数量
    unsigned int num_planes_ = 0;
    // 格式要求的分配容量与完整NV12图像的最小跨度。
    std::size_t sizeimage_ = 0;
    std::size_t min_payload_size_ = 0;

    // 保存驱动确认的实际视频格式，而非在回调中写死1920x1080
    std::uint32_t width_ = 0;
    std::uint32_t height_ = 0;
    std::uint32_t stride_ = 0;
    std::uint32_t pixel_format_ = 0;

    // 标记视频流是否已经成功执行STREAMON
    bool streaming_ = false;
    // 标记驱动端是否已经成功分配Buffer
    bool buffers_allocated_ = false;
    std::uint64_t dma_buf_pool_id_ = 0;
    // 保存全部Buffer的用户态映射信息
    std::vector<BufferMapping> buffers_;
    std::unique_ptr<vision::V4L2FramePool> frame_pool_;
};
