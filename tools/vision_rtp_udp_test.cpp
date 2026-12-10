
#include "stream/h264_annexb.h"
#include "stream/rtp_h264_packetizer.h"
#include "stream/udp_rtp_sender.h"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

int main(int argc, char* argv[])
{
    if (argc != 4) {
        std::cerr
            << "Usage: vision_rtp_udp_test "
            << "<single_frame.h264> <ipv4> <port>\n";
        return 2;
    }

    // 1. 检查UDP目标端口。
    unsigned long port = 0;

    try {
        std::size_t parsed = 0;
        const std::string arg = argv[3];

        port = std::stoul(arg, &parsed);

        if (parsed != arg.size() ||
            port == 0 || port > 65535) {
            throw std::invalid_argument("port out of range");
        }
    } catch (const std::exception& e) {
        std::cerr << "Invalid port: " << e.what() << '\n';
        return 2;
    }

    // 2. 读取单帧H.264文件。
    std::ifstream input(
        argv[1],
        std::ios::binary | std::ios::ate
    );

    if (!input) {
        std::cerr << "Cannot open H.264 input\n";
        return 1;
    }

    const std::streamoff file_size = input.tellg();

    // 当前仅测试单帧，限制最大8MiB。
    if (file_size <= 0 ||
        file_size > 8LL * 1024 * 1024) {
        std::cerr << "Invalid single-frame file size\n";
        return 1;
    }

    std::vector<std::uint8_t> bytes(
        static_cast<std::size_t>(file_size)
    );

    input.seekg(0);

    if (!input.read(
        reinterpret_cast<char*>(bytes.data()),
        static_cast<std::streamsize>(bytes.size()))) {
        std::cerr << "Cannot read H.264 input\n";
        return 1;
    }

    // 3. 检查文件里只有一个图像切片。
    // 这是当前单帧测试的限制，不是通用H.264约束。
    std::vector<vision::H264NaluView> nalus;
    std::string error;

    if (!vision::splitAnnexB(
        bytes.data(), bytes.size(), nalus, error)) {
        std::cerr << "Annex-B parse failed: "
                  << error << '\n';
        return 1;
    }

    std::size_t picture_slices = 0;

    for (const auto& nalu : nalus) {
        if (nalu.type >= 1 && nalu.type <= 5) {
            ++picture_slices;
        }
    }

    if (picture_slices != 1) {
        std::cerr
            << "Expected exactly one picture slice, got "
            << picture_slices << '\n';
        return 1;
    }

    // 4. 初始化UDP发送器。
    vision::UdpRtpSender sender;

    if (!sender.open(
        argv[2],
        static_cast<std::uint16_t>(port))) {
        return 1;
    }

    // 5. 初始化RTP打包器。
    // 固定序列号、SSRC、时间戳只用于本次测试。
    vision::RtpH264Packetizer packetizer(
        1000, 0x11223344, 96
    );

    constexpr std::uint32_t kTimestamp = 90000;

    // 6. 将H.264访问单元打包，通过UDP发送。
    const bool ok = packetizer.packetizeAccessUnit(
        bytes.data(),
        bytes.size(),
        kTimestamp,

        [&](const std::uint8_t* packet,
            std::size_t length) -> bool {

            if (!sender.sendPacket(packet, length)) {
                return false;
            }

            // 只用于本次UDP回环测试，降低接收队列突发压力。
            // 正式1080P60实时发送不能逐包固定休眠1ms。
            std::this_thread::sleep_for(
                std::chrono::milliseconds(1)
            );

            return true;
        },

        error
    );

    if (!ok) {
        std::cerr << "RTP UDP send failed: "
                  << error << '\n';
        return 1;
    }

    std::cout
        << "UDP RTP packets sent: "
        << sender.sentPackets() << '\n'
        << "RTP datagram bytes sent: "
        << sender.sentBytes() << '\n'
        << "Single-frame RTP UDP test passed\n";

    return 0;
}
