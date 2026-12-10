#include "stream/rtp_h264_packetizer.h"
#include "stream/h264_annexb.h"

#include <algorithm>
#include <array>
#include <cstring>

namespace vision 
{
    RtpH264Packetizer::RtpH264Packetizer(std::uint16_t initial_sequence,std::uint32_t ssrc,std::uint8_t payload_type) noexcept
    : sequence_(initial_sequence),
      ssrc_(ssrc),
      payload_type_(payload_type)
    {
    }

    bool RtpH264Packetizer::emitPacket(const std::uint8_t* payload,std::size_t payload_size,std::uint32_t timestamp,bool marker,const RtpPacketCallback& on_packet,std::string& error)
    {
        if (payload == nullptr ||payload_size == 0 ||payload_size > kMaxPayloadSize) 
        {
            error = "Invalid RTP payload length";
            return false;
        }

        // 使用固定大小的临时数组，避免每个RTP包都堆分配。
        std::array<std::uint8_t,kRtpHeaderSize + kMaxPayloadSize> packet{};

        // RTP Version=2，未使用Padding/Extension/CSRC。
        packet[0] = 0x80;

        // 高1位为Marker，低7位为Payload Type。
        packet[1] = static_cast<std::uint8_t>((marker ? 0x80 : 0) | payload_type_);

        // 序列号：16位，采用网络字节序（大端）。
        packet[2] = static_cast<std::uint8_t>(sequence_ >> 8);
        packet[3] = static_cast<std::uint8_t>(sequence_);

        // 时间戳：32位，采用网络字节序。
        packet[4] = static_cast<std::uint8_t>(timestamp >> 24);
        packet[5] = static_cast<std::uint8_t>(timestamp >> 16);
        packet[6] = static_cast<std::uint8_t>(timestamp >> 8);
        packet[7] = static_cast<std::uint8_t>(timestamp);

        // SSRC：32位，采用网络字节序。
        packet[8]  = static_cast<std::uint8_t>(ssrc_ >> 24);
        packet[9]  = static_cast<std::uint8_t>(ssrc_ >> 16);
        packet[10] = static_cast<std::uint8_t>(ssrc_ >> 8);
        packet[11] = static_cast<std::uint8_t>(ssrc_);

        // RTP Header后面紧跟媒体载荷。
        std::memcpy(packet.data() + kRtpHeaderSize,payload,payload_size);

        // 同步交付当前RTP包。
        if (!on_packet(packet.data(),kRtpHeaderSize + payload_size)) 
        {
            error = "RTP packet consumer rejected packet";
            return false;
        }

        // 每成功交付一个RTP包，序列号加1。
        // uint16_t可自然回绕。
        ++sequence_;

        return true;
    }
    bool RtpH264Packetizer::packetizeAccessUnit(const std::uint8_t* annexb,std::size_t length,std::uint32_t timestamp,const RtpPacketCallback& on_packet,std::string& error)
    {
        AccessUnit unit;
        return prepareAccessUnit(annexb, length, unit, error) &&
            packetizePrepared(unit, timestamp, on_packet, error);
    }

    bool RtpH264Packetizer::prepareAccessUnit(const std::uint8_t* annexb, std::size_t length,
                                            AccessUnit& unit, std::string& error)
    {
        unit.packet_count = 0;
        if (!splitAnnexB(annexb, length, unit.nalus.data(), unit.nalus.size(), unit.nalu_count, error))
        {
            return false;
        }
        bool has_vcl = false;
        for (std::size_t index = 0; index < unit.nalu_count; ++index)
        {
            const auto& nalu = unit.nalus[index];
            has_vcl |= nalu.type >= 1 && nalu.type <= 5;
            unit.packet_count += nalu.size <= kMaxPayloadSize ? 1 :
                1 + (nalu.size - 2) / (kMaxPayloadSize - 2);
        }
        if (!has_vcl) 
        {
            error = "Access unit has no picture slice";
            unit.packet_count = 0;
            return false;
        }
        return true;
    }

    bool RtpH264Packetizer::packetizePrepared(const AccessUnit& unit, std::uint32_t timestamp,
                                            const RtpPacketCallback& on_packet, std::string& error)
    {
        if (!on_packet || payload_type_ > 127 || unit.packet_count == 0)
        {
            error = "Invalid RTP access unit, callback or payload type";
            return false;
        }
        // 2. 按码流顺序处理每一个NALU。
        for (std::size_t index = 0; index < unit.nalu_count; ++index)
        {

            const auto& nalu = unit.nalus[index];

            const bool last_nalu = (index + 1 == unit.nalu_count);

            // 3. 小NALU：直接放进一个RTP包。
            if (nalu.size <= kMaxPayloadSize) 
            {
                if (!emitPacket(nalu.data,nalu.size,timestamp,last_nalu,on_packet,error)) 
                {
                    return false;
                }

                continue;
            }

            // 4. 大NALU：使用FU-A分片。
            const std::uint8_t original_header = nalu.data[0];

            // 每个FU-A需要两个额外字节：
            // FU Indicator + FU Header。
            const std::size_t max_chunk = kMaxPayloadSize - 2;

            // 跳过原始NALU Header，从后续数据开始分片。
            std::size_t offset = 1;

            while (offset < nalu.size) 
            {
                const std::size_t chunk = std::min(max_chunk,nalu.size - offset);

                const bool first = (offset == 1);

                const bool last =(offset + chunk == nalu.size);

                std::array<std::uint8_t,kMaxPayloadSize> payload{};

                // FU Indicator：
                // 保留原NALU的F和NRI位，
                // 类型设置为28（FU-A）。
                payload[0] = static_cast<std::uint8_t>((original_header & 0xE0) | 28);

                // FU Header：
                // S表示起始分片，E表示结束分片。
                // 低5位保存原NALU类型。
                payload[1] = static_cast<std::uint8_t>((first ? 0x80 : 0) |(last ? 0x40 : 0) |(original_header & 0x1F));

                // 拷贝本次分片的数据。
                std::memcpy(payload.data() + 2,nalu.data + offset,chunk);

                // 只有整个视频帧的最后一个RTP包，
                // 才能设置Marker位。
                if (!emitPacket(payload.data(),chunk + 2,timestamp,last_nalu && last,on_packet,error)) 
                {
                    return false;
                }

                offset += chunk;
            }
        }

        return true;
    }

} // namespace vision
