
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace vision 
{
    namespace perf { class Session; }

    // RTP over UDP发送器。
    // 只负责发送已经封装好的RTP数据报，
    // 不负责H.264解析、RTP包头生成或RTSP会话控制。
    class UdpRtpSender final {
    public:
        UdpRtpSender() = default;
        ~UdpRtpSender();

        UdpRtpSender(const UdpRtpSender&) = delete;
        UdpRtpSender& operator=(const UdpRtpSender&) = delete;

        // 初始化UDP Socket，并设置目标IPv4地址与端口。
        bool open(const std::string& destination_ip,
                std::uint16_t port);

        // 发送一个完整的RTP包。
        // 不接管data指向的内存。
        bool sendPacket(const std::uint8_t* data,
                        std::size_t length);
        bool sendPacketAsync(const std::uint8_t* data, std::size_t length,
                             perf::Session* profile, bool& retry_available) noexcept;

        // 关闭Socket，允许后续重新open。
        void close() noexcept;

        std::uint64_t sentPackets() const noexcept {
            return sent_packets_;
        }

        std::uint64_t sentBytes() const noexcept {
            return sent_bytes_;
        }

    private:
        bool sendDatagram(const std::uint8_t* data, std::size_t length,
                          perf::Session* profile, bool asynchronous, bool& retry_available) noexcept;
        int socket_fd_ = -1;

        std::uint64_t sent_packets_ = 0;
        std::uint64_t sent_bytes_ = 0;
    };

} // namespace vision
