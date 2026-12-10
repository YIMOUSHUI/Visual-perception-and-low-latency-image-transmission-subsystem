
#include "camera/v4l2_capture.h"
#include "encoder/mpp_encoder.h"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <vector>
#include <string>     // std::stoul、std::string
#include <exception>  // 捕获命令行参数转换异常

int main(int argc, char* argv[])
{
    const bool copy_only = argc >= 3 && std::string(argv[argc - 1]) == "--copy";
    const int positional_count = argc - (copy_only ? 1 : 0);
    if (positional_count != 2 && positional_count != 3)
    {
        std::cerr
            << "Usage: vision_live_encode_test <output.h264> [frames] [--copy]\n";
        return 2;
    }

    // 默认采集120帧，允许命令行指定更长的测试。
    // 限制最大3600帧，避免误输入造成无限采集。
    unsigned int frame_count = 120;

    if (positional_count == 3)
    {
        try {
            const std::string arg = argv[2];
            std::size_t parsed = 0;

            const auto value = std::stoul(arg, &parsed);

            if (parsed != arg.size() || value < 2 || value > 3600) {
                std::cerr << "Frame count must be 2-3600\n";
                return 2;
            }

            frame_count = static_cast<unsigned int>(value);
        } catch (const std::exception& ex) {
            std::cerr << "Invalid frame count: "
                    << ex.what() << '\n';
            return 2;
        }
    }

    // 1. 创建H.264文件。
    // 编码结果是一段连续的H.264裸码流，不是MP4文件。
    std::ofstream output(
        argv[1],
        std::ios::binary | std::ios::trunc
    );

    if (!output) {
        std::cerr << "Cannot open H.264 output file\n";
        return 1;
    }

    // 2. 获取驱动确认的实际 NV12 布局。
    V4L2Capture camera("/dev/video-camera0");
    if (!camera.initialize(!copy_only)) {
        std::cerr << "Camera initialization failed\n";
        return 1;
    }

    // 3. 使用相机的行跨度配置 MPP，保持 60 FPS 和 8 Mbps 的编码目标。
    EncoderConfig config{};
    config.width = static_cast<int>(camera.width());
    config.height = static_cast<int>(camera.height());
    config.hor_stride = static_cast<int>(camera.stride());
    config.ver_stride = config.height;

    MppEncoder encoder;
    if (!encoder.initialize(config)) {
        std::cerr << "MPP initialization failed\n";
        return 1;
    }

    // 4. 准备编码结果容器和测试统计变量。
    // vector在不同帧之间复用，减少重复分配。
    std::vector<std::uint8_t> h264;
    h264.reserve(1024 * 1024);

    unsigned int encoded_count = 0;
    std::uint64_t total_bytes = 0;

    // 统计整个encodeFrame()调用的耗时。
    // 包含输入处理、MPP提交、取回码流及相关处理，
    // 不等同于硬件编码器单独执行的时间。
    double encode_total_ms = 0.0;
    double encode_max_ms = 0.0;

    // 用V4L2序列号检测可能出现的采集丢帧。
    bool has_previous = false;
    std::uint32_t previous_sequence = 0;
    std::uint64_t sequence_gaps = 0;

    // 5. 定义同步回调。
    // 每当Camera成功DQBUF一帧，就执行一次这个Lambda。
    auto on_frame = [&](const VideoFrameView& frame) -> bool 
    {
        // 检查序列号是否存在跳号。
        if (has_previous) 
        {
            const std::uint64_t expected_sequence =
                static_cast<std::uint64_t>(previous_sequence) + 1;

            if (frame.sequence > expected_sequence) 
            {
                const auto missed =
                    frame.sequence - expected_sequence;

                sequence_gaps += missed;

                std::cerr
                    << "V4L2 sequence gap: missed "
                    << missed << " frames\n";
            } else if (frame.sequence < previous_sequence) {
                // 序号重置或回绕时，不直接计算为丢帧。
                std::cerr
                    << "V4L2 sequence moved backward\n";
            }
        }

        previous_sequence = frame.sequence;
        has_previous = true;

        // 6. 记录从处理 NV12 输入到取得 H.264 输出的时间。
        const auto encode_start = std::chrono::steady_clock::now();

        const bool encode_ok = encoder.encodeFrame(frame, h264);

        const auto encode_end = std::chrono::steady_clock::now();

        const double encode_ms = std::chrono::duration<double, std::milli>(encode_end - encode_start).count();

        encode_total_ms += encode_ms;

        if (encode_ms > encode_max_ms) 
        {
            encode_max_ms = encode_ms;
        }

        if (!encode_ok) 
        {
            std::cerr
                << "MPP encode failed at frame "
                << encoded_count + 1 << '\n';
            return false;
        }

        // 7. 将本帧编码数据追加到同一个H.264文件。
        // 第一帧包含前面encodeFrame加入的SPS/PPS。
        output.write(
            reinterpret_cast<const char*>(h264.data()),
            static_cast<std::streamsize>(h264.size())
        );

        if (!output) {
            std::cerr << "H.264 file write failed\n";
            return false;
        }

        total_bytes += h264.size();
        ++encoded_count;

        // 8. 每300帧或最后一帧报告一次进度。
        if (encoded_count == 1 ||
            encoded_count % 300 == 0 ||
            encoded_count == frame_count) 
        {
            std::cout
                << "Encoded " << encoded_count
                << "/" << frame_count
                << ", V4L2 sequence=" << frame.sequence
                << ", H264 bytes=" << h264.size()
                << '\n';
        }

        // 返回true，表示当前帧处理成功。
        // Camera随后负责QBUF归还这个V4L2 Buffer。
        return true;
    };

    // 9. 正式启动摄像头采集和同步编码。
    // 统计完整采集编码过程的实际耗时。
    const auto start = std::chrono::steady_clock::now();

    const bool capture_ok = camera.captureFrames(frame_count, on_frame);

    const auto end = std::chrono::steady_clock::now();
    const auto stats = encoder.inputStats();

    // 先释放MPP对外部DMA-BUF的引用，再释放V4L2 Buffer。
    // 采集循环已经结束，不会再提交新的图像。
    encoder.close();
    camera.close();

    // 10. 完成文件写入，检查磁盘错误。
    output.close();

    if (!output) 
    {
        std::cerr << "H.264 output close failed\n";
        return 1;
    }

    if (!capture_ok || encoded_count != frame_count) 
    {
        std::cerr << "Live encoding test failed\n";
        return 1;
    }

    const double seconds =
        std::chrono::duration<double>(end - start).count();

    if (seconds <= 0.0) {
        std::cerr << "Invalid measurement duration\n";
        return 1;
    }

    std::cout
        << "========== Live Encoding Result ==========\n"
        << "Encoded frames: " << encoded_count << '\n'
        << "DMA-BUF input frames: " << stats.dma_buf_frames << '\n'
        << "Copied input frames: " << stats.copied_frames << '\n'
        << "Elapsed time: " << seconds << " s\n"
        << "End-to-end FPS: "
        << static_cast<double>(encoded_count) / seconds << '\n'
        << "H.264 total bytes: " << total_bytes << '\n'
        << "Encode avg: "
        << encode_total_ms / encoded_count << " ms\n"
        << "Encode max: "
        << encode_max_ms << " ms\n"
        << "V4L2 sequence gaps: " << sequence_gaps << '\n'
        << "Output: " << argv[1] << '\n'
        << "Live encoding test passed\n";

    return 0;
}
