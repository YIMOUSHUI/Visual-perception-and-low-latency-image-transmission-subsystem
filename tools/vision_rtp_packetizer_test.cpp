
#include "stream/rtp_h264_packetizer.h"
#include "stream/h264_annexb.h"
#include "stream/h264_sei.h"
#include "common/pipeline_profile.h"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

// 从RTP包中读取32位大端整数。
std::uint32_t read32(
    const std::vector<std::uint8_t>& packet,
    std::size_t offset)
{
    return
        (std::uint32_t(packet[offset]) << 24) |
        (std::uint32_t(packet[offset + 1]) << 16) |
        (std::uint32_t(packet[offset + 2]) << 8) |
        std::uint32_t(packet[offset + 3]);
}

// 验证分包后能否逐字节恢复原始NALU。
bool verify(
    vision::RtpH264Packetizer& packetizer,
    const std::vector<std::uint8_t>& annexb,
    std::uint32_t timestamp,
    const std::string& name)
{
    std::vector<vision::H264NaluView> source;
    std::string error;

    if (!vision::splitAnnexB(
        annexb.data(), annexb.size(), source, error
    )) {
        std::cerr << name << ": " << error << '\n';
        return false;
    }

    std::vector<std::vector<std::uint8_t>> packets;

    const std::uint16_t first_sequence =
        packetizer.nextSequence();

    // 测试程序复制每个RTP包，以便检查。
    // 正式发送模块不需要这样保存全部数据。
    vision::RtpH264Packetizer::AccessUnit unit;
    if (!vision::RtpH264Packetizer::prepareAccessUnit(annexb.data(), annexb.size(), unit, error) ||
        !packetizer.packetizePrepared(
        unit,
        timestamp,
        [&](const std::uint8_t* data, std::size_t length) {
            packets.emplace_back(data, data + length);
            return true;
        },
        error
    )) {
        std::cerr << name << ": " << error << '\n';
        return false;
    }
    if (unit.packet_count != packets.size()) { return false; }

    std::vector<std::vector<std::uint8_t>> rebuilt;
    std::vector<std::uint8_t> assembling;

    for (std::size_t i = 0; i < packets.size(); ++i) {
        const auto& p = packets[i];

        const std::uint16_t sequence =
            static_cast<std::uint16_t>(first_sequence + i);

        const bool marker = (p[1] & 0x80) != 0;

        // 检查RTP Header、网络字节序、Marker和包长度。
        if (p.size() <= 12 ||
            p.size() > 1212 ||
            p[0] != 0x80 ||
            (p[1] & 0x7F) != 96 ||
            p[2] != (sequence >> 8) ||
            p[3] != (sequence & 0xFF) ||
            read32(p, 4) != timestamp ||
            read32(p, 8) != 0x11223344 ||
            marker != (i + 1 == packets.size())) {

            std::cerr << name
                      << ": invalid RTP header, packet "
                      << i << '\n';
            return false;
        }

        const std::uint8_t type = p[12] & 0x1F;
        if (type == 6 && marker) { return false; }

        if (type != 28) {
            // 单NALU包：RTP Payload就是完整NALU。
            if (!assembling.empty()) return false;

            rebuilt.emplace_back(
                p.begin() + 12,
                p.end()
            );
        } else {
            // FU-A：检查并重新拼接原始NALU。
            if (p.size() < 15) return false;

            const bool start = (p[13] & 0x80) != 0;
            const bool end = (p[13] & 0x40) != 0;

            if (start) {
                if (!assembling.empty() || end) {
                    return false;
                }

                // 根据FU Indicator和FU Header恢复NAL Header。
                assembling.push_back(
                    static_cast<std::uint8_t>(
                        (p[12] & 0xE0) |
                        (p[13] & 0x1F)
                    )
                );
            } else if (assembling.empty()) {
                return false;
            }

            assembling.insert(
                assembling.end(),
                p.begin() + 14,
                p.end()
            );

            if (end) {
                rebuilt.push_back(std::move(assembling));
                assembling.clear();
            }
        }
    }

    if (!assembling.empty() ||
        rebuilt.size() != source.size()) {
        return false;
    }

    // 逐字节比较，不仅检查长度。
    for (std::size_t i = 0; i < source.size(); ++i) {
        if (rebuilt[i].size() != source[i].size ||
            !std::equal(
                rebuilt[i].begin(),
                rebuilt[i].end(),
                source[i].data
            )) {
            std::cerr << name
                      << ": NALU mismatch at "
                      << i << '\n';
            return false;
        }
    }

    std::cout << name << " PASS: "
              << source.size() << " NALUs, "
              << packets.size() << " RTP packets\n";

    return true;
}

} // namespace

int main(int argc, char* argv[])
{
    if (argc > 2) {
        std::cerr
            << "Usage: vision_rtp_packetizer_test [input.h264]\n";
        return 2;
    }

    // 固定SSRC与起始序列号仅用于可重复测试。
    vision::RtpH264Packetizer packetizer(
        1000, 0x11223344
    );

    // 测试1：SPS、PPS和IDR组成一个访问单元。
    const std::vector<std::uint8_t> small = {
        0,0,0,1,0x67,0x42,0,0x1F,
        0,0,1,0x68,0xCE,0x3C,0x80,
        0,0,0,1,0x65,0x88,0x84
    };

    if (!verify(
        packetizer, small, 90000, "SPS+PPS+IDR"
    )) {
        return 1;
    }

    // 测试2：约520KB的大NALU，验证FU-A分片和恢复。
    // 数据是合成的，仅用于分包测试，不要求可解码。
    std::vector<std::uint8_t> large = {
        0,0,0,1,0x65
    };

    large.insert(large.end(), 519921, 0x55);

    if (!verify(
        packetizer, large, 91500, "FU-A 520KB"
    )) {
        return 1;
    }

    // 测试3：验证16位RTP序列号回绕。
    vision::RtpH264Packetizer wrap(
        65534, 0x11223344
    );

    if (!verify(
        wrap, small, 101000, "Sequence wraparound"
    )) {
        return 1;
    }

    vision::H264SeiBuilder builder;
    vision::VisionSei metadata{};
    metadata.width = 1920;
    metadata.height = 1080;
    const auto sei = builder.build(metadata);
    using vision::H264Bytes;
    using vision::perf::Picture;
    using vision::perf::annexBPicture;
    std::vector<std::uint8_t> prefixed;
    prefixed.reserve(large.size() + 1200);
    const auto* storage = prefixed.data();
    const H264Bytes headers{small.data(), 15};
    const std::array<std::uint8_t, 6> aud{0,0,0,1,9,0xf0};
    std::vector<std::uint8_t> source_with_aud(aud.begin(), aud.end());
    source_with_aud.insert(source_with_aud.end(), large.begin(), large.end());
    std::vector<vision::H264NaluView> order;
    std::string error;
    if (!vision::writeH264AccessUnit(headers, sei, {large.data(), large.size()}, prefixed) ||
        prefixed.data() != storage || annexBPicture(prefixed.data(), prefixed.size()) != Picture::Idr ||
        !vision::splitAnnexB(prefixed.data(), prefixed.size(), order, error) || order.size() != 4 ||
        order[0].type != 7 || order[1].type != 8 || order[2].type != 6 || order[3].type != 5 ||
        !verify(packetizer, prefixed, 102000, "SPS+PPS+SEI+IDR FU-A"))
    {
        return 1;
    }
    auto p_slice = large;
    p_slice[4] = 0x41;
    if (!vision::writeH264AccessUnit({}, sei, {p_slice.data(), p_slice.size()}, prefixed) ||
        prefixed.data() != storage || annexBPicture(prefixed.data(), prefixed.size()) != Picture::Predicted ||
        !vision::splitAnnexB(prefixed.data(), prefixed.size(), order, error) ||
        order.size() != 2 || order[0].type != 6 || order[1].type != 1 ||
        !verify(packetizer, prefixed, 103500, "SEI+P FU-A") ||
        !vision::writeH264AccessUnit(headers, sei, {source_with_aud.data(), source_with_aud.size()}, prefixed) ||
        !vision::splitAnnexB(prefixed.data(), prefixed.size(), order, error) ||
        order.size() != 5 || order[0].type != 9 || order[1].type != 7 ||
        order[2].type != 8 || order[3].type != 6 || order[4].type != 5)
    {
        return 1;
    }

    // 测试4：可选，从真实H.264文件取出最大的图像NALU。
    if (argc == 2) {
        std::ifstream in(
            argv[1],
            std::ios::binary | std::ios::ate
        );

        if (!in) {
            std::cerr << "Cannot open H.264 file\n";
            return 1;
        }

        const std::streamoff file_size = in.tellg();

        if (file_size <= 0 ||
            file_size > 128LL * 1024 * 1024) {
            std::cerr << "Invalid input file size\n";
            return 1;
        }

        std::vector<std::uint8_t> data(
            static_cast<std::size_t>(file_size)
        );

        in.seekg(0);

        if (!in.read(
            reinterpret_cast<char*>(data.data()),
            static_cast<std::streamsize>(data.size())
        )) {
            std::cerr << "Cannot read H.264 file\n";
            return 1;
        }

        std::vector<vision::H264NaluView> nalus;
        std::string error;

        if (!vision::splitAnnexB(
            data.data(), data.size(), nalus, error
        )) {
            std::cerr << error << '\n';
            return 1;
        }

        // 只选择真实图像切片，不把SEI等当作完整帧。
        const vision::H264NaluView* largest = nullptr;

        for (const auto& nalu : nalus) {
            if ((nalu.type == 1 || nalu.type == 5) &&
                (largest == nullptr ||
                 nalu.size > largest->size)) {
                largest = &nalu;
            }
        }

        if (largest == nullptr) {
            std::cerr << "No H.264 picture slices\n";
            return 1;
        }

        // 为选出的NALU重新增加Annex-B起始码。
        std::vector<std::uint8_t> one = {
            0,0,0,1
        };

        one.insert(
            one.end(),
            largest->data,
            largest->data + largest->size
        );

        if (!verify(
            packetizer, one, 93000, "Real largest NALU"
        )) {
            return 1;
        }
    }

    std::cout << "All RTP packetizer tests passed\n";
    return 0;
}
