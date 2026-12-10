#include "camera/v4l2_capture.h"
#include "camera/capture_stop_event.h"
#include "common/pipeline_profile.h"

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <utility>
#include <array>       // 保存VIDIOC_QUERYBUF使用的v4l2_plane数组
#include <atomic>
#include <sys/mman.h>  // mmap()、munmap()
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <chrono>    // 统计采集耗时和FPS
#include <poll.h>    // poll()等待摄像头产生新帧
#include <exception>  // 捕获上层帧回调抛出的标准异常
#include <optional>

namespace {
    std::atomic<std::uint64_t> next_dma_buf_pool_id{1};

    std::string fourccToString(std::uint32_t value)
    {
        return {
            static_cast<char>(value & 0xff),
            static_cast<char>((value >> 8) & 0xff),
            static_cast<char>((value >> 16) & 0xff),
            static_cast<char>((value >> 24) & 0xff)
        };
    }
}

V4L2Capture::V4L2Capture(std::string device_path):device_path_(std::move(device_path))
{
}

V4L2Capture::~V4L2Capture()
{
    close();
}

int V4L2Capture::ioctlRetry(int fd,unsigned long request,void* arg)
{
    int ret;

    do {
        ret = ::ioctl(fd, request, arg);
    } 
    while (ret == -1 && errno == EINTR);

    return ret;
}

bool V4L2Capture::initialize(bool export_dma_buffers, unsigned requested_buffers)
{
    if (fd_ != -1)
    {
        std::cerr << "Camera already initialized\n";
        return false;
    }

    if (requested_buffers < 4)
    {
        std::cerr << "At least four V4L2 buffers must be requested\n";
        return false;
    }
    fd_ = ::open(device_path_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);

    if (fd_ == -1)
    {
        std::cerr << "open(" << device_path_ << "): " << std::strerror(errno) << '\n';
        return false;
    }

    if (!queryCapabilities() || !queryFormat() || !allocateBuffers(requested_buffers, export_dma_buffers))
    {
        close();
        return false;
    }

    dma_buf_pool_id_ = next_dma_buf_pool_id.fetch_add(1, std::memory_order_relaxed);
    frame_pool_ = std::make_unique<vision::V4L2FramePool>(bufferCount(), this,
        [](void* camera, unsigned index) noexcept
        {
            return static_cast<V4L2Capture*>(camera)->queueBuffer(index);
        });
    return true;
}

bool V4L2Capture::queryCapabilities()
{
    v4l2_capability cap{};

    if (ioctlRetry(fd_, VIDIOC_QUERYCAP, &cap) == -1) {
        std::cerr << "VIDIOC_QUERYCAP: "<< std::strerror(errno) << '\n';
        return false;
    }

    const std::uint32_t flags = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;

    std::cout << "Driver: " << cap.driver << '\n'
              << "Card: " << cap.card << '\n';

    if (!(flags & V4L2_CAP_VIDEO_CAPTURE_MPLANE) ||!(flags & V4L2_CAP_STREAMING)) 
    {

        std::cerr
            << "Device does not support "
               "multiplanar streaming capture\n";

        return false;
    }

    return true;
}

bool V4L2Capture::queryFormat()
{
    v4l2_format fmt{};

    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

    if (ioctlRetry(fd_, VIDIOC_G_FMT, &fmt) == -1) {
        std::cerr << "VIDIOC_G_FMT: "
                  << std::strerror(errno) << '\n';
        return false;
    }

    const auto& pix = fmt.fmt.pix_mp;

    // 后续MMAP必须知道一个Buffer包含几个内存平面。
    // Plane数量由驱动返回，不能根据NV12名称自行推测。
    if (pix.num_planes == 0 || pix.num_planes > VIDEO_MAX_PLANES) 
    {
        std::cerr << "Invalid number of V4L2 planes\n";
        return false;
    }
    
    num_planes_ = pix.num_planes;

    // 当前采集测试针对RK3576的1920x1080 NV12单内存平面格式。
    // 避免将其他格式的数据错误保存成连续的NV12文件。
    if (pix.width != 1920 || pix.height != 1080 || pix.pixelformat != V4L2_PIX_FMT_NV12 || num_planes_ != 1)
    {
        std::cerr << "Unsupported format for NV12 capture test\n";
        return false;
    }

    const auto& plane_format = pix.plane_fmt[0];
    // 连续NV12的Y和UV使用相同行跨度，UV有一半的行数。
    const std::uint64_t min_payload_size =
        static_cast<std::uint64_t>(plane_format.bytesperline) * (pix.height + pix.height / 2);
    if (plane_format.bytesperline < pix.width || plane_format.bytesperline % 2 != 0 ||
        plane_format.sizeimage < min_payload_size)
    {
        std::cerr << "Invalid NV12 layout: bytesperline=" << plane_format.bytesperline
                  << ", sizeimage=" << plane_format.sizeimage
                  << ", required=" << min_payload_size << '\n';
        return false;
    }
    sizeimage_ = plane_format.sizeimage;
    min_payload_size_ = static_cast<std::size_t>(min_payload_size);

    // 保存驱动协商后的实际格式。
    // 后续每次DQBUF时，统一使用这些参数构造VideoFrameView。
    width_ = pix.width;
    height_ = pix.height;
    stride_ = plane_format.bytesperline;
    pixel_format_ = pix.pixelformat;

    std::cout
        << "Resolution: "
        << pix.width << 'x' << pix.height << '\n'
        << "Pixel format: "
        << fourccToString(pix.pixelformat) << '\n'
        << "Memory planes: "
        << static_cast<unsigned>(pix.num_planes) << '\n';

    for (unsigned i = 0;i < pix.num_planes && i < VIDEO_MAX_PLANES;++i) 
    {
        std::cout
            << "Plane[" << i << "] bytesperline="
            << pix.plane_fmt[i].bytesperline
            << ", sizeimage="
            << pix.plane_fmt[i].sizeimage
            << '\n';
    }

    return true;
}

bool V4L2Capture::allocateBuffers(unsigned int requested_count, bool export_dma_buffers)
{
    // 1. 向驱动请求分配Buffer
    v4l2_requestbuffers req{};

    req.count = requested_count;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;

    if (ioctlRetry(fd_, VIDIOC_REQBUFS, &req) == -1) {
        std::cerr << "VIDIOC_REQBUFS failed: "
                  << std::strerror(errno) << '\n';
        return false;
    }

    // 驱动实际分配的数量可能与请求数量不同
    buffers_allocated_ = (req.count > 0);

    std::cout << "Allocated buffers: " << req.count << " (requested " << requested_count << ")\n";

    if (req.count < 4) {
        std::cerr << "Insufficient V4L2 buffers\n";
        return false;
    }

    // 为每个驱动Buffer准备一个用户态管理对象
    buffers_.resize(req.count);

    // 2. 遍历驱动实际分配的每个Buffer
    for (unsigned int i = 0; i < req.count; ++i) 
    {
        // 多平面API需要额外传入Plane数组
        std::array<v4l2_plane, VIDEO_MAX_PLANES> planes{};
        v4l2_buffer buf{};

        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        buf.length = num_planes_;
        buf.m.planes = planes.data();

        // 3. 查询当前Buffer的映射偏移和长度
        if (ioctlRetry(fd_, VIDIOC_QUERYBUF, &buf) == -1) {
            std::cerr << "VIDIOC_QUERYBUF failed: "
                      << std::strerror(errno) << '\n';
            return false;
        }

        if (buf.length != num_planes_) {
            std::cerr << "Unexpected plane count\n";
            return false;
        }

        auto& mapping = buffers_[i];
        mapping.planes.resize(num_planes_);//防止数组越界访问

        // 4. 多平面API要求分别映射各个Plane
        for (unsigned int p = 0; p < num_planes_; ++p) {

            const auto length = planes[p].length;
            const auto offset = planes[p].m.mem_offset;

            if (length < sizeimage_) {
                std::cerr << "V4L2 plane capacity " << length
                          << " is smaller than sizeimage " << sizeimage_ << '\n';
                return false;
            }

            // 建立Buffer与用户进程虚拟地址空间的映射
            void* address = ::mmap(
                nullptr,
                length,
                PROT_READ | PROT_WRITE,
                MAP_SHARED,
                fd_,
                offset
            );

            if (address == MAP_FAILED) {
                std::cerr << "mmap failed: "
                          << std::strerror(errno) << '\n';
                return false;
            }

            // 记录地址和长度，供后续访问和释放
            mapping.planes[p].address = address;
            mapping.planes[p].length = length;

            if (export_dma_buffers)
            {
                v4l2_exportbuffer exported{};

                exported.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
                exported.index = i;
                exported.plane = p;
                exported.flags = O_RDWR | O_CLOEXEC;
                exported.fd = -1;

                if (ioctlRetry(fd_, VIDIOC_EXPBUF, &exported) == -1)
                {
                    std::cerr << "VIDIOC_EXPBUF failed, using MMAP, buffer=" << i
                              << ", plane=" << p
                              << ", error=" << std::strerror(errno) << '\n';
                }
                else if (exported.fd < 0)
                {
                    std::cerr << "VIDIOC_EXPBUF returned invalid FD, using MMAP, buffer="
                              << i << ", plane=" << p << '\n';
                }
                else
                {
                    mapping.planes[p].dma_buf_fd = exported.fd;
                    std::cout << "DMA-BUF exported, buffer=" << i
                              << ", plane=" << p
                              << ", fd=" << exported.fd
                              << ", capacity=" << length << '\n';
                }
            }

            std::cout << "Buffer[" << i
                      << "] Plane[" << p
                      << "] mapped: "
                      << length << " bytes\n";
        }
    }

    return true;
}

bool V4L2Capture::queueBuffer(unsigned int index)
{
    // 只能操作已经申请并完成映射的Buffer
    if (index >= buffers_.size()) {
        std::cerr << "Invalid buffer index: "<< index << '\n';
        return false;
    }

    // RKISP采用VIDEO_CAPTURE_MPLANE接口。
    // 即使当前每个Buffer只有1个Plane，也必须传递Plane数组。
    std::array<v4l2_plane, VIDEO_MAX_PLANES> planes{};
    v4l2_buffer buf{};

    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.length = num_planes_;
    buf.m.planes = planes.data();

    // 填入已经查询并映射的Plane容量
    for (unsigned int p = 0; p < num_planes_; ++p)
    {
        planes[p].length = static_cast<__u32>(buffers_[index].planes[p].length);
    }

    // 把空Buffer交给驱动，驱动之后可以向其中写入图像 立即通知驱动
    if (ioctlRetry(fd_, VIDIOC_QBUF, &buf) == -1) {
        std::cerr << "VIDIOC_QBUF[" << index << "]: "   << std::strerror(errno) << '\n';
        return false;
    }

    return true;
}

bool V4L2Capture::startStreaming()
{
    if (fd_ == -1 || buffers_.empty() || streaming_) {
        std::cerr << "Camera is not ready to stream\n";
        return false;
    }

    // 先将全部空Buffer放入驱动的待填充队列
    for (unsigned int i = 0; i < buffers_.size(); ++i) {
        if (!queueBuffer(i)) {
            return false;
        }
    }

    // STREAMON接收的是Buffer类型，而不是v4l2_buffer结构体
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

    if (ioctlRetry(fd_, VIDIOC_STREAMON, &type) == -1) {
        std::cerr << "VIDIOC_STREAMON: "
                  << std::strerror(errno) << '\n';
        return false;
    }

    streaming_ = true;
    frame_pool_->start();
    std::cout << "V4L2 streaming started\n";

    return true;
}

void V4L2Capture::stopStreaming() noexcept
{
    if (!streaming_) {
        return;
    }

    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

    // 停止采集，并将Buffer从驱动队列中移除
    if (ioctlRetry(fd_, VIDIOC_STREAMOFF, &type) == -1) {
        std::cerr << "VIDIOC_STREAMOFF: "
                  << std::strerror(errno) << '\n';
    }

    streaming_ = false;
    std::cout << "V4L2 streaming stopped\n";
}

bool V4L2Capture::captureFrames(unsigned int frame_count, const FrameCallback& on_frame,
                                vision::perf::Session* profile)
{
    if (!on_frame) { return false; }
    const auto ok = captureLeases(frame_count, [&](const vision::V4L2FrameLease& lease)
    {
        return on_frame(lease.view());
    }, profile, -1);
    if (frame_pool_) { frame_pool_->drainAndStop([this] { stopStreaming(); }); }
    return ok;
}

bool V4L2Capture::captureLeases(unsigned int frame_count, const LeaseCallback& on_frame,
                                vision::perf::Session* profile, int stop_fd)
{
    namespace perf = vision::perf;
    // 本轮测试要求：已初始化、单Plane NV12、至少采集2帧。
    if (fd_ == -1 || buffers_.empty() ||
        num_planes_ != 1 || min_payload_size_ == 0 ||
        frame_count < 2 || streaming_ || !on_frame) 
    {

        std::cerr << "Invalid camera capture state\n";
        return false;
    }

    // 先把全部Buffer入队，再执行STREAMON。
    if (!startStreaming()) {
        // 启动失败时可能已有部分Buffer入队。
        // 关闭设备，统一回收所有资源，避免状态不一致。
        close();
        return false;
    }

    using Clock = std::chrono::steady_clock;
    Clock::time_point first_time{};
    Clock::time_point last_time{};

    std::optional<perf::Session> local_profile;
    if constexpr (perf::enabled)
    {
        if (!profile)
        {
            profile = &local_profile.emplace();
        }
        profile->beginCapture();
    }
    perf::CaptureContext profile_context(profile);
    perf::CameraContinuity continuity;

    unsigned int completed = 0;
    unsigned int bad_frames = 0;
    bool ok = true;

    while (completed < frame_count) 
    {
        if (frame_pool_->failed()) { return false; }
        const auto ready = vision::waitForCapture(fd_, stop_fd);
        if (ready == vision::CapturePoll::Stopped) { return !frame_pool_->failed(); }
        if (ready == vision::CapturePoll::Retry) { continue; }
        if (ready == vision::CapturePoll::Timeout)
        {
            std::cerr << "Camera capture timeout\n";
            ok = false;
            break;
        }
        if (ready == vision::CapturePoll::Error)
        {
            std::cerr << "Camera poll failed\n";
            ok = false;
            break;
        }

        // 2. 从驱动的完成队列取回一个Buffer。
        std::array<v4l2_plane, VIDEO_MAX_PLANES> planes{};
        v4l2_buffer buf{};

        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.length = num_planes_;
        buf.m.planes = planes.data();

        if (ioctlRetry(fd_, VIDIOC_DQBUF, &buf) == -1) 
        {
            // 非阻塞设备暂时没有完成帧时，重新等待。
            if (errno == EAGAIN) 
            {
                continue;
            }

            std::cerr << "VIDIOC_DQBUF: " << std::strerror(errno) << '\n';
            ok = false;
            break;
        }

        const auto dqbuf_us = perf::enabled ? perf::monotonicUs() : -1;
        const auto timestamp_us = static_cast<std::int64_t>(buf.timestamp.tv_sec) * 1000000LL +
            buf.timestamp.tv_usec;
        const auto timestamp_mode = buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK;
        if constexpr (perf::enabled)
        {
            continuity.record(buf.sequence, timestamp_us,
                              timestamp_mode | (buf.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK));
            if (timestamp_mode == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
                timestamp_us > 0 && dqbuf_us >= timestamp_us)
            {
                perf::sample(perf::Metric::DqDelay, perf::toUs(static_cast<std::uint64_t>(dqbuf_us - timestamp_us)));
            }
            else
            {
                perf::add(perf::Count::BadDqDelay);
            }
        }

        // 3. 检查驱动返回的Buffer是否属于我们的Buffer池。
        if (buf.index >= buffers_.size() ||buf.length != num_planes_) 
        {
            std::cerr << "Invalid dequeued buffer\n";
            ok = false;
            break;
        }

        // 驱动可以用ERROR标志报告当前帧数据不可靠。
        if (buf.flags & V4L2_BUF_FLAG_ERROR) 
        {
            perf::add(perf::Count::V4l2Errors);

            if (!queueBuffer(buf.index)) 
            {
                ok = false;
                break;
            }

            // 防止设备连续产生错误帧时无限循环。
            if (++bad_frames > 10) 
            {
                std::cerr << "Too many corrupted frames\n";
                ok = false;
                break;
            }

            if constexpr (perf::enabled) { profile->tick(); }
            continue;
        }

        const auto& mapping = buffers_[buf.index].planes[0];
        const auto& plane = planes[0];

        // 4. 校验本帧的有效数据范围。
        // bytesused包含data_offset，先验证范围再计算实际载荷。
        if (plane.data_offset > plane.bytesused ||
            plane.bytesused > mapping.length ||
            min_payload_size_ > plane.bytesused - plane.data_offset)
        {

            std::cerr << "Invalid frame payload: bytesused="
                      << plane.bytesused
                      << ", data_offset=" << plane.data_offset
                      << ", capacity=" << mapping.length
                      << ", required=" << min_payload_size_ << '\n';

            ok = false;
            break;
        }

        // 5. 在每次成功DQBUF时记录时间，统计实际采集FPS。
        const auto now = Clock::now();
        if (completed == 0) 
        {
            first_time = now;
        }

        last_time = now;
        ++completed;

        // 6. 填充当前槽位的只读元数据，回调可以保留租约。
        // 当前Buffer已DQBUF，图像数据暂时由用户程序使用。
        VideoFrameView frame{};
        frame.data = static_cast<const std::uint8_t*>(mapping.address) + plane.data_offset;
        frame.size = plane.bytesused - plane.data_offset;
        if (mapping.dma_buf_fd >= 0)
        {
            frame.dma_buf_fd = mapping.dma_buf_fd;
            frame.dma_buf_capacity = mapping.length;
            frame.dma_buf_offset = plane.data_offset;
            frame.dma_buf_pool_id = dma_buf_pool_id_;
        }
        frame.width = width_;
        frame.height = height_;
        frame.stride = stride_;
        frame.pixel_format = pixel_format_;
        frame.sequence = buf.sequence;
        frame.buffer_index = buf.index;
        // 保留驱动报告的原始时间戳。
        // timestamp_flags用于区分时间戳的时钟类型。
        frame.timestamp_us = timestamp_us;
        frame.timestamp_flags = timestamp_mode;

        unsigned in_flight = 0;
        auto lease = frame_pool_->acquire(buf.index, frame, in_flight);
        if (!lease)
        {
            std::cerr << "Dequeued a V4L2 slot still owned by the frame pool\n";
            return false;
        }
        if constexpr (perf::enabled) { profile->observeInFlight(in_flight); }

        bool handled = false;
        const auto callback_begin = perf::mark();
        try 
        {
            handled = on_frame(lease);
        } 
        catch (const std::exception& ex)
        {
            std::cerr << "Frame callback exception: " << ex.what() << '\n';
        } 
        catch (...)
        {
            std::cerr << "Unknown frame callback exception\n";
        }

        if (!handled) 
        {
            std::cerr << "Frame callback failed\n";
            ok = false;
            break;
        }

        lease.reset();
        if constexpr (perf::enabled)
        {
            perf::elapsed(perf::Metric::Callback, callback_begin);
            profile->tick();
        }

        if (frame_pool_->failed())
        {
            ok = false;
            break;
        }
    }

    if (!ok || completed != frame_count)
    {
        return false;
    }
    // N帧之间有N-1个时间间隔。
    const double seconds = std::chrono::duration<double>(last_time - first_time).count();

    if (seconds <= 0.0) 
    {
        std::cerr << "Invalid capture duration\n";
        return false;
    }

    const double fps = static_cast<double>(completed - 1) / seconds;

    std::cout << "Captured frames: " << completed << '\n'
              << "Capture duration: " << seconds << " s\n"
              << "Average FPS: " << fps << '\n';

    return true;
}


void V4L2Capture::releaseBuffers() noexcept
{
    for (auto& buffer : buffers_)
    {
        for (auto& plane : buffer.planes)
        {
            if (plane.dma_buf_fd >= 0)
            {
                if (::close(plane.dma_buf_fd) == -1)
                {
                    std::cerr << "DMA-BUF close failed: " << std::strerror(errno) << '\n';
                }

                plane.dma_buf_fd = -1;
            }

            if (plane.address != nullptr)
            {
                if (::munmap(plane.address, plane.length) == -1)
                {
                    std::cerr << "munmap failed: " << std::strerror(errno) << '\n';
                }

                plane.address = nullptr;
                plane.length = 0;
            }
        }
    }

    buffers_.clear();

    if (fd_ != -1 && buffers_allocated_)
    {
        v4l2_requestbuffers req{};

        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        req.memory = V4L2_MEMORY_MMAP;
        req.count = 0;

        if (ioctlRetry(fd_, VIDIOC_REQBUFS, &req) == -1)
        {
            std::cerr << "Buffer release failed: " << std::strerror(errno) << '\n';
        }

        buffers_allocated_ = false;
    }
}


void V4L2Capture::close() noexcept
{   
    if (frame_pool_)
    {
        frame_pool_->drainAndStop([this] { stopStreaming(); });
        frame_pool_.reset();
    }
    // 先解除MMAP映射，并释放驱动Buffer
    releaseBuffers();

    if (fd_ != -1) 
    {
        ::close(fd_);
        fd_ = -1;
    }
    
    num_planes_ = 0;
    sizeimage_ = 0;
    min_payload_size_ = 0;
    // 关闭后清除上一次读取的图像格式
    width_ = 0;
    height_ = 0;
    stride_ = 0;
    pixel_format_ = 0;

    dma_buf_pool_id_ = 0;
}
