// MPP部分版本的Buffer接口宏需要MODULE_TAG，用于日志定位
#define MODULE_TAG "vision_mpp_encoder"

#include <array>
#include <cstring>            // std::memcpy
#include <iostream>
#include <limits>
#include <memory>
#include <linux/videodev2.h>  // V4L2_PIX_FMT_NV12
#include <mpp_buffer.h>
#include <mpp_frame.h>         // MPP_FMT_YUV420SP
#include <mpp_packet.h>
#include "encoder/mpp_encoder.h"
#include "common/pipeline_profile.h"
#include <rk_venc_cfg.h>
#include <rk_venc_cmd.h>  // MPP_ENC_RC_MODE_CBR

namespace {

void releasePacket(void* packet) noexcept
{
    mpp_packet_deinit(&packet);
}

using PacketHandle = std::unique_ptr<void, decltype(&releasePacket)>;

void releaseBuffer(void* buffer) noexcept
{
    mpp_buffer_put(buffer);
}

} // namespace

MppEncoder::~MppEncoder()
{
    close();
}

bool MppEncoder::initialize(const EncoderConfig& config)
{
    // 防止同一个对象被重复初始化
    if (ctx_ != nullptr || initialized_) 
    {
        std::cerr << "MPP encoder already created\n";
        return false;
    }

    // 1. 创建MPP上下文，同时获得MPI函数接口表
    MPP_RET ret = mpp_create(&ctx_, &mpi_);
    if (ret != MPP_OK || ctx_ == nullptr || mpi_ == nullptr) 
    {
        std::cerr << "mpp_create failed, ret=" << ret << '\n';
        close();
        return false;
    }

    // 使用 MPP 同步输入任务，成功提交返回后可释放 MppFrame 描述对象。
    MppPollType input_timeout = MPP_POLL_BLOCK;
    MppPollType output_timeout = static_cast<MppPollType>(5000);
    if (mpi_->control(ctx_, MPP_SET_INPUT_TIMEOUT, &input_timeout) != MPP_OK ||
        mpi_->control(ctx_, MPP_SET_OUTPUT_TIMEOUT, &output_timeout) != MPP_OK)
    {
        std::cerr << "MPP timeout configuration failed\n";
        close();
        return false;
    }

    // 2. 初始化为编码器实例，编码协议选择H.264/AVC
    ret = mpp_init(ctx_,MPP_CTX_ENC,MPP_VIDEO_CodingAVC);
    if (ret != MPP_OK) 
    {
        std::cerr << "mpp_init failed, ret=" << ret << '\n';
        close();
        return false;
    }

    // MPP上下文初始化成功后，提交H.264编码参数。
    // 如果配置失败，必须销毁已经创建的上下文。
    if (!configureEncoder(config)) 
    {
        std::cerr << "MPP encoder configuration failed\n";
        close();
        return false;
    }

    input_stats_ = {};
    initialized_ = true;

    std::cout << "MPP H.264 encoder initialized\n";
    return true;
}

bool MppEncoder::configureEncoder(const EncoderConfig& config)
{
    // 1. 检查输入参数。
    // NV12是YUV420格式，图像宽高必须满足色度采样要求。
    if (config.width <= 0 ||
        config.height <= 0 ||
        config.width % 2 != 0 ||
        config.height % 2 != 0 ||
        config.hor_stride < config.width ||
        config.hor_stride % 2 != 0 ||
        config.ver_stride != config.height ||
        config.fps <= 0 ||
        config.bitrate <= 0 ||
        config.bitrate > 100000000 ||
        config.gop <= 0 ||
        config.idr.min_i_prop < 10 || config.idr.max_i_prop > 100 ||
        config.idr.min_i_prop > config.idr.max_i_prop ||
        config.idr.qp_min_i < 0 || config.idr.qp_max_i > 51 ||
        config.idr.qp_min_i > config.idr.qp_max_i)
    {

        std::cerr << "Invalid MPP encoder config\n";
        return false;
    }

    const auto stride = static_cast<std::size_t>(config.hor_stride);
    const auto height = static_cast<std::size_t>(config.height);
    const auto aligned_height = (height + 15) & ~std::size_t(15);
    const auto capacity_rows = aligned_height + aligned_height / 2;
    if (stride > std::numeric_limits<std::size_t>::max() / capacity_rows)
    {
        std::cerr << "MPP input size overflow\n";
        return false;
    }

    // 2. 创建临时配置对象。
    // 它和MppCtx不同：MppCtx是编码器实例，
    // MppEncCfg是用来描述编码参数的临时配置对象。
    MppEncCfg cfg = nullptr;

    MPP_RET ret = mpp_enc_cfg_init(&cfg);

    if (ret != MPP_OK || cfg == nullptr) 
    {
        std::cerr << "mpp_enc_cfg_init failed, ret="<< ret << '\n';

        if (cfg != nullptr) 
        {
            mpp_enc_cfg_deinit(cfg);
        }
        return false;
    }

    // 3. 先读取MPP的默认配置。
    // 在默认值基础上修改所需字段，避免其他配置未初始化。
    ret = mpi_->control(ctx_, MPP_ENC_GET_CFG, cfg);

    if (ret != MPP_OK) 
    {
        std::cerr << "MPP_ENC_GET_CFG failed, ret=" << ret << '\n';

        mpp_enc_cfg_deinit(cfg);
        return false;
    }

    // 封装参数设置操作，必须检查每个配置键的返回值。
    auto set = [&](const char* name, RK_S32 value) -> bool 
    {
        const MPP_RET result = mpp_enc_cfg_set_s32(cfg, name, value);

        if (result != MPP_OK) 
        {
            std::cerr << "MPP config failed: " << name << ", ret=" << result << '\n';
            return false;
        }

        return true;
    };

    // 有些MPP版本使用denorm，有些使用denom。
    // 两种键名尝试成功任意一个即可。
    auto setDenominator = [&](const char* modern, const char* legacy) -> bool 
    {
        if (mpp_enc_cfg_set_s32(cfg, modern, 1) == MPP_OK) 
        {
            return true;
        }

        if (mpp_enc_cfg_set_s32(cfg, legacy, 1) == MPP_OK) 
        {
            return true;
        }

        std::cerr << "Unsupported FPS denominator key\n";
        return false;
    };

    // 4. 配置原始输入图像。
    // MPP_FMT_YUV420SP对应NV12。
    bool ok =
        set("prep:width", config.width) &&
        set("prep:height", config.height) &&
        set("prep:hor_stride", config.hor_stride) &&
        set("prep:ver_stride", config.ver_stride) &&
        set("prep:format", MPP_FMT_YUV420SP) &&
        set("codec:type", MPP_VIDEO_CodingAVC);

    // 5. 配置CBR码率控制。
    // bps_target为期望码率，max/min给出控制范围。
    // 这里使用约±6.25%的初始码率边界。
    if (ok)
    {
        ok =
            set("rc:mode", MPP_ENC_RC_MODE_CBR) &&
            set("rc:bps_target", config.bitrate) &&
            set("rc:bps_max",
                config.bitrate + config.bitrate / 16) &&
            set("rc:bps_min",
                config.bitrate - config.bitrate / 16) &&
            set("rc:min_i_prop", config.idr.min_i_prop) &&
            set("rc:max_i_prop", config.idr.max_i_prop) &&
            set("rc:qp_min_i", config.idr.qp_min_i) &&
            set("rc:qp_max_i", config.idr.qp_max_i);
    }

    // 6. 配置固定输入/输出帧率。
    // fps = num / denominator，例如60/1。
    if (ok) 
    {
        ok =
            set("rc:fps_in_flex", 0) &&
            set("rc:fps_in_num", config.fps) &&
            setDenominator("rc:fps_in_denom","rc:fps_in_denorm") &&
            set("rc:fps_out_flex", 0) &&
            set("rc:fps_out_num", config.fps) &&
            setDenominator("rc:fps_out_denom","rc:fps_out_denorm") &&
            set("rc:gop", config.gop);
    }

    // 7. 设置H.264参数。
    // High Profile / Level 4.2，适用于本轮1080P60目标。
    if (ok)
    {
        ok = set("h264:profile", 100) && set("h264:level", 42);
    }

    // 8. 将修改后的配置提交给MPP编码器。
    if (ok) 
    {
        ret = mpi_->control(ctx_, MPP_ENC_SET_CFG, cfg);

        if (ret != MPP_OK) 
        {
            std::cerr << "MPP_ENC_SET_CFG failed, ret="<< ret << '\n';
            ok = false;
        }
    }

    // 9. 配置已经提交，释放临时配置对象。
    // 不要在这里销毁MppCtx，编码器实例还要继续使用。
    mpp_enc_cfg_deinit(cfg);

    if (!ok)
    {
        return false;
    }

    // 保存配置，后面检查输入视频帧时会用到。
    MppPacket raw_header = nullptr;
    ret = mpp_packet_init(&raw_header, header_storage_.data(), header_storage_.size());
    PacketHandle header(raw_header, releasePacket);
    if (ret != MPP_OK || !header) { return false; }
    mpp_packet_set_length(header.get(), 0);
    ret = mpi_->control(ctx_, MPP_ENC_GET_HDR_SYNC, header.get());
    const auto* header_data = static_cast<const std::uint8_t*>(mpp_packet_get_pos(header.get()));
    header_size_ = mpp_packet_get_length(header.get());
    if (ret != MPP_OK || !header_data || header_size_ == 0 || header_size_ > header_storage_.size())
    {
        std::cerr << "MPP H.264 header generation failed, ret=" << ret << '\n';
        return false;
    }
    if (header_data != header_storage_.data())
    {
        std::memmove(header_storage_.data(), header_data, header_size_);
    }
    config_ = config;
    input_size_ = stride * (height + height / 2);
    // 预留容量对齐，不改变 MPP 中 Y/UV 的实际偏移。
    copy_capacity_ = stride * capacity_rows;

    std::cout
        << "MPP config applied: "
        << config.width << 'x' << config.height
        << " NV12, fps=" << config.fps
        << ", bitrate=" << config.bitrate
        << ", gop=" << config.gop
        << ", i_prop=" << config.idr.min_i_prop << '-' << config.idr.max_i_prop
        << ", i_qp=" << config.idr.qp_min_i << '-' << config.idr.qp_max_i
        << '\n';

    return true;
}

bool MppEncoder::allocateCopyBuffer()
{
    if (input_buffer_ != nullptr)
    {
        return true;
    }

    MppBufferGroup group = nullptr;
    const auto group_ret = mpp_buffer_group_get(&group, MPP_BUFFER_TYPE_DRM,
                                                MPP_BUFFER_INTERNAL, MODULE_TAG, __func__);
    if (group_ret != MPP_OK || group == nullptr)
    {
        if (group != nullptr)
        {
            mpp_buffer_group_put(group);
        }
        std::cerr << "MPP copy buffer group allocation failed, ret=" << group_ret << '\n';
        return false;
    }

    MppBuffer buffer = nullptr;
    const auto buffer_ret = mpp_buffer_get(group, &buffer, copy_capacity_);
    if (buffer_ret != MPP_OK || buffer == nullptr)
    {
        if (buffer != nullptr)
        {
            mpp_buffer_put(buffer);
        }
        mpp_buffer_group_put(group);
        std::cerr << "MPP copy buffer allocation failed, ret=" << buffer_ret << '\n';
        return false;
    }

    buffer_group_ = group;
    input_buffer_ = buffer;
    return true;
}

void MppEncoder::releaseImportedBuffers() noexcept
{
    for (auto& entry : imported_buffers_)
    {
        if (entry.buffer != nullptr)
        {
            mpp_buffer_put(entry.buffer);
        }
        entry = {};
    }

    imported_pool_id_ = 0;
}

bool MppEncoder::requestIdr() noexcept
{
    return initialized_ && mpi_->control(ctx_, MPP_ENC_SET_IDR_FRAME, nullptr) == MPP_OK;
}

bool MppEncoder::encodeFrame(
    const VideoFrameView& frame,
    std::vector<std::uint8_t>& output,
    const std::vector<vision::Nv12Box>& boxes,
    const std::vector<vision::Nv12RoiVertex>& roi_vertices,
    bool* is_idr, std::size_t max_output_bytes, vision::H264Bytes sei_annexb, bool require_dma)
{
    namespace perf = vision::perf;
    output.clear();
    if (is_idr) { *is_idr = false; }

    if (!initialized_ ||
        frame.width != static_cast<std::uint32_t>(config_.width) ||
        frame.height != static_cast<std::uint32_t>(config_.height) ||
        frame.stride != static_cast<std::uint32_t>(config_.hor_stride) ||
        frame.pixel_format != V4L2_PIX_FMT_NV12 ||
        frame.size < input_size_)
    {
        std::cerr << "Invalid MPP input frame: " << frame.width << 'x' << frame.height
                  << ", stride=" << frame.stride << ", payload=" << frame.size
                  << ", required=" << input_size_ << '\n';
        return false;
    }

    if (frame.dma_buf_pool_id != 0 && frame.dma_buf_pool_id != imported_pool_id_)
    {
        releaseImportedBuffers();
        imported_pool_id_ = frame.dma_buf_pool_id;
    }

    MppBuffer source_buffer = nullptr;
    std::unique_ptr<void, decltype(&releaseBuffer)> temporary_import(nullptr, releaseBuffer);
    // VEPU 从 DMA-BUF 起点读 Y。带偏移或容量不足时使用 MPP 自有缓冲区。
    if (boxes.empty() && roi_vertices.empty() &&
        frame.dma_buf_fd >= 0 && frame.dma_buf_offset == 0 &&
        frame.dma_buf_capacity >= copy_capacity_)
    {
        auto* cached = frame.dma_buf_pool_id != 0 && frame.buffer_index < imported_buffers_.size()
            ? &imported_buffers_[frame.buffer_index] : nullptr;
        if (cached && cached->fd == frame.dma_buf_fd)
        {
            source_buffer = cached->buffer;
        }
        else
        {
            MppBufferInfo info{};
            info.type = MPP_BUFFER_TYPE_EXT_DMA;
            info.fd = frame.dma_buf_fd;
            info.size = frame.dma_buf_capacity;

            MppBuffer imported = nullptr;
            const auto import_ret = mpp_buffer_import(&imported, &info);
            temporary_import.reset(imported);
            if (import_ret == MPP_OK && imported != nullptr)
            {
                source_buffer = imported;
            }
            else
            {
                std::cerr << "MPP DMA-BUF import failed, fd=" << frame.dma_buf_fd
                          << ", ret=" << import_ret << '\n';
            }

            if (cached)
            {
                if (cached->buffer) { mpp_buffer_put(cached->buffer); }
                *cached = {frame.dma_buf_fd, source_buffer};
                if (source_buffer != nullptr)
                {
                    temporary_import.release();
                }
            }
        }
    }

    const bool direct_input = source_buffer != nullptr;
    if (!direct_input)
    {
        if (require_dma)
        {
            std::cerr << "MPP requires DMA-BUF in sei/off mode; use VISION_OSD_MODE=cpu for software fallback\n";
            return false;
        }
        if (frame.data == nullptr)
        {
            std::cerr << "No readable NV12 data for MPP copy fallback\n";
            return false;
        }

        if (!allocateCopyBuffer())
        {
            return false;
        }

        void* dst = mpp_buffer_get_ptr(input_buffer_);
        if (dst == nullptr)
        {
            std::cerr << "MPP copy buffer is not mapped\n";
            return false;
        }

        // 旧版 SDK 未暴露同步 API。拷贝缓冲区沿用默认非缓存 DRM 分配。
#ifdef mpp_buffer_sync_begin
        if (mpp_buffer_sync_begin(input_buffer_) != MPP_OK)
        {
            std::cerr << "MPP copy buffer CPU access failed\n";
            return false;
        }
#endif
        
        // 复制V4L2原始NV12画面到MPP自有Buffer。
        const auto osd_begin = perf::mark();
        std::memcpy(dst, frame.data, input_size_);

        // 先画琥珀色ROI边界，再画绿色人员框。
        // 两者只改写MPP自己的NV12拷贝，绝不改摄像头DMA-BUF。
        if (!roi_vertices.empty())
        {
            const bool roi_ok = vision::drawNv12RoiPolygon(
                static_cast<std::uint8_t*>(dst),
                input_size_, config_.width, config_.height,
                config_.hor_stride, roi_vertices
            );
            if (!roi_ok)
            {
                perf::add(perf::Count::OsdErrors);
            }
        }

        // P4.5.2：只修改MPP内部缓冲区，不修改摄像头Buffer。
        if (!boxes.empty())
        {
            const bool osd_ok = vision::drawNv12Boxes(
                static_cast<std::uint8_t*>(dst),
                input_size_,
                config_.width,
                config_.height,
                config_.hor_stride,
                boxes
            );

            if (!osd_ok)
            {
                // OSD失败时保留视频编码，避免影响RTSP。
                perf::add(perf::Count::OsdErrors);
            }
        }

        perf::elapsed(perf::Metric::CopyAndDraw, osd_begin);

#ifdef mpp_buffer_sync_end
        if (mpp_buffer_sync_end(input_buffer_) != MPP_OK)
        {
            std::cerr << "MPP copy buffer synchronization failed\n";
            return false;
        }
#endif

        source_buffer = input_buffer_;
    }

    MppFrame input_frame = nullptr;
    auto ret = mpp_frame_init(&input_frame);
    if (ret != MPP_OK || input_frame == nullptr)
    {
        std::cerr << "mpp_frame_init failed, ret=" << ret << '\n';
        if (input_frame != nullptr)
        {
            mpp_frame_deinit(&input_frame);
        }
        return false;
    }

    mpp_frame_set_width(input_frame, config_.width);
    mpp_frame_set_height(input_frame, config_.height);
    mpp_frame_set_hor_stride(input_frame, config_.hor_stride);
    mpp_frame_set_ver_stride(input_frame, config_.ver_stride);
    mpp_frame_set_fmt(input_frame, MPP_FMT_YUV420SP);
    mpp_frame_set_pts(input_frame, frame.timestamp_us);
    mpp_frame_set_eos(input_frame, 0);
    mpp_frame_set_buffer(input_frame, source_buffer);

    const auto encode_begin = perf::mark();
    ret = mpi_->encode_put_frame(ctx_, input_frame);
    mpp_frame_deinit(&input_frame);
    if (ret != MPP_OK)
    {
        std::cerr << "encode_put_frame failed, ret=" << ret << '\n';
        close();
        return false;
    }

    // 由 MPP 的内部池管理输出，调用方只释放已经取到的 Packet。
    MppPacket raw_packet = nullptr;
    ret = mpi_->encode_get_packet(ctx_, &raw_packet);
    const auto encode_end = perf::mark();
    PacketHandle packet(raw_packet, releasePacket);
    if (ret != MPP_OK || !packet)
    {
        std::cerr << "encode_get_packet failed or timed out, ret=" << ret << '\n';
        packet.reset();
        close();
        return false;
    }

    const auto* encoded = static_cast<const std::uint8_t*>(mpp_packet_get_pos(packet.get()));
    const auto len = mpp_packet_get_length(packet.get());
    if ((mpp_packet_is_partition(packet.get()) && !mpp_packet_is_eoi(packet.get())) ||
        encoded == nullptr || len == 0)
    {
        std::cerr << "MPP returned incomplete or empty H.264 output\n";
        packet.reset();
        close();
        return false;
    }

    const auto picture = (is_idr || perf::enabled) ?
        perf::annexBPicture(encoded, len) : perf::Picture::Other;
    if (is_idr) { *is_idr = picture == perf::Picture::Idr; }
    if constexpr (perf::enabled)
    {
        const auto elapsed_us = perf::toUs(encode_end - encode_begin);
        if (picture == perf::Picture::Idr)
        {
            perf::sample(perf::Metric::EncodeI, elapsed_us);
            perf::add(perf::Count::IFrames);
            perf::add(perf::Count::IBytes, len);
        }
        else if (picture == perf::Picture::Predicted)
        {
            perf::sample(perf::Metric::EncodeP, elapsed_us);
            perf::add(perf::Count::PFrames);
            perf::add(perf::Count::PBytes, len);
        }
        else
        {
            perf::sample(perf::Metric::EncodeOther, elapsed_us);
        }
    }

    if (direct_input)
    {
        ++input_stats_.dma_buf_frames;
        perf::add(perf::Count::DmaFrames);
    }
    else
    {
        ++input_stats_.copied_frames;
        perf::add(perf::Count::CopyFrames);
    }

    const auto header_bytes = (!header_written_ || (is_idr && *is_idr)) ? header_size_ : 0;
    if (max_output_bytes != 0 &&
        (header_bytes > max_output_bytes || sei_annexb.size > max_output_bytes - header_bytes ||
         len > max_output_bytes - header_bytes - sei_annexb.size))
    {
        return true;
    }
    if (!vision::writeH264AccessUnit({header_storage_.data(), header_bytes},
                                   sei_annexb, {encoded, len}, output))
    {
        std::cerr << "MPP output has no Annex-B picture for SEI\n";
        return false;
    }
    header_written_ = true;
    return true;
}

void MppEncoder::close() noexcept
{
    // mpp_destroy负责释放MPP上下文及其关联资源
    if (ctx_ != nullptr) 
    {
        const MPP_RET ret = mpp_destroy(ctx_);
        if (ret != MPP_OK)
        {
            std::cerr << "mpp_destroy failed, ret=" << ret << '\n';
        }

        ctx_ = nullptr;
    }

    // MPP上下文已销毁，不再使用这些外部输入Buffer。
    releaseImportedBuffers();

    // 编码器实例销毁后，释放本类持有的MPP Buffer引用。
    // 必须先释放各Buffer，再释放BufferGroup。
    if (input_buffer_ != nullptr)
    {
        mpp_buffer_put(input_buffer_);
        input_buffer_ = nullptr;
    }

    if (buffer_group_ != nullptr) 
    {
        mpp_buffer_group_put(buffer_group_);
        buffer_group_ = nullptr;
    }
    // 下一次初始化时需要重新输出SPS/PPS
    header_written_ = false;

    // mpi_由MPP创建接口提供，不需要单独delete
    mpi_ = nullptr;
    initialized_ = false;

    // 清除已保存的配置状态；不会影响已经销毁的MPP上下文。
    config_ = EncoderConfig{};
    input_size_ = 0;
    copy_capacity_ = 0;
}

