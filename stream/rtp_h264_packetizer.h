#pragma once

#include "stream/h264_annexb.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace vision 
{

    // 同步回调：每生成一个RTP包立即交给上层。
    // 回调不能在返回后继续使用packet指针。
    using RtpPacketCallback = std::function<bool(const std::uint8_t*, std::size_t)>;

    class RtpH264Packetizer final 
    {
    public:
        // RTP固定头为12字节。
        static constexpr std::size_t kRtpHeaderSize = 12;

        // 每个RTP包最多承载1200字节H.264载荷。
        // 不包括12字节RTP Header。
        static constexpr std::size_t kMaxPayloadSize = 1200;

        struct AccessUnit
        {
            std::array<H264NaluView, 256> nalus;
            std::size_t nalu_count = 0;
            std::size_t packet_count = 0;
        };

        static bool prepareAccessUnit(const std::uint8_t* annexb, std::size_t length,
                                      AccessUnit& unit, std::string& error);
        bool packetizePrepared(const AccessUnit& unit, std::uint32_t timestamp,
                               const RtpPacketCallback& on_packet, std::string& error);

        RtpH264Packetizer(
            std::uint16_t initial_sequence,//快递单号（16 位无符号整数）。每生成一个 RTP 包就自动 +1
            std::uint32_t ssrc,//发件人唯一指纹（32 位随机数）。全称 Synchronization Source。
            std::uint8_t payload_type = 96//货物类型编码（7 位编号）。RTP 协议规定 96 ~ 127 为动态负载类型，行业惯例用 96 代表“这个盒子里装的是 H.264 视频数据”。
        ) noexcept;

        // 输入一个完整视频帧（Access Unit）的Annex-B数据。
        // timestamp是90kHz时钟下的RTP时间戳。
        // 失败时返回false，并填写error。
        bool packetizeAccessUnit(
            const std::uint8_t* annexb,
            std::size_t length,
            std::uint32_t timestamp,//90kHz 时钟下的 RTP 时间戳
            const RtpPacketCallback& on_packet,//每拼好一个包 网络层发走
            std::string& error
        );

        std::uint16_t nextSequence() const noexcept {
            return sequence_;
        }

    private:
        // 生成一个RTP包，并通过回调立即交给上层。
        bool emitPacket(
            const std::uint8_t* payload,
            std::size_t payload_size,
            std::uint32_t timestamp,
            bool marker,
            const RtpPacketCallback& on_packet,
            std::string& error
        );

        std::uint16_t sequence_;
        std::uint32_t ssrc_;
        std::uint8_t payload_type_;
    };

} // namespace vision
