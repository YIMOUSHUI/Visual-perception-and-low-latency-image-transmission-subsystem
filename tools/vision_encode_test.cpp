
#include "encoder/mpp_encoder.h"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <vector>
#include <linux/videodev2.h>

int main(int argc, char* argv[])
{
    if (argc != 3) 
    {
        std::cerr
            << "Usage: vision_encode_test <input.nv12> <output.h264>\n";
        return 2;
    }

    // 当前测试固定为1920x1080、单Plane、紧密排列NV12
    constexpr std::size_t kFrameSize = 1920 * 1080 * 3 / 2;

    // 1. 读取已有的V4L2采集文件
    std::ifstream input(argv[1], std::ios::binary);

    if (!input) 
    {
        std::cerr << "Cannot open NV12 input file\n";
        return 1;
    }

    std::vector<std::uint8_t> raw(kFrameSize);

    input.read(reinterpret_cast<char*>(raw.data()),static_cast<std::streamsize>(raw.size()));

    if (input.gcount() !=static_cast<std::streamsize>(kFrameSize) ||input.peek() != std::char_traits<char>::eof()) 
    {
        std::cerr << "Invalid NV12 file size\n";
        return 1;
    }

    // 2. 初始化H.264编码器
    EncoderConfig config{};
    MppEncoder encoder;

    if (!encoder.initialize(config)) 
    {
        std::cerr << "MPP encoder initialization failed\n";
        return 1;
    }

    // 3. 用已有VideoFrameView描述当前NV12图像
    VideoFrameView frame{};

    frame.data = raw.data();
    frame.size = raw.size();
    frame.width = 1920;
    frame.height = 1080;
    frame.stride = 1920;
    frame.pixel_format = V4L2_PIX_FMT_NV12;
    frame.timestamp_us = 0;

    // 4. 提交一帧，获得H.264压缩码流
    std::vector<std::uint8_t> h264;

    if (!encoder.encodeFrame(frame, h264)) 
    {
        std::cerr << "MPP frame encoding failed\n";
        return 1;
    }

    // 5. 保存编码结果
    std::ofstream output(argv[2],std::ios::binary | std::ios::trunc);
    if (!output)
    {
        std::cerr << "Cannot create H.264 output file\n";
        return 1;
    }

    output.write(
        reinterpret_cast<const char*>(h264.data()),
        static_cast<std::streamsize>(h264.size())
    );

    output.close();

    if (!output) 
    {
        std::cerr << "Failed to save H.264 stream\n";
        return 1;
    }

    std::cout << "H.264 output saved: "
              << h264.size() << " bytes\n"
              << "Vision encode test passed\n";

    return 0;
}
