
#include "stream/udp_rtp_sender.h"
#include "common/pipeline_profile.h"

#include <arpa/inet.h>    // inet_pton、htons
#include <cerrno>         // errno
#include <cstring>       // strerror
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <sys/socket.h>  // socket、connect、send
#include <unistd.h>      // close

namespace vision {

    UdpRtpSender::~UdpRtpSender()
    {
        close();
    }

    bool UdpRtpSender::open(const std::string& destination_ip,std::uint16_t port)
    {
        // 1. 禁止重复打开。
        if (socket_fd_ >= 0 || port == 0) 
        {
            std::cerr << "Invalid UDP sender state or port\n";
            return false;
        }

        // 2. 创建IPv4 UDP Socket。
        socket_fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (socket_fd_ < 0) 
        {
            std::cerr << "UDP socket failed: " << std::strerror(errno) << '\n';
            return false;
        }

        // 3. 设置目标服务器的IP与端口。
        sockaddr_in destination{};
        destination.sin_family = AF_INET;
        destination.sin_port = htons(port);

        if (::inet_pton(AF_INET,destination_ip.c_str(),&destination.sin_addr) != 1)
        {
            std::cerr << "Invalid destination IPv4 address\n";
            close();
            return false;
        }

        // 4. 为UDP Socket指定默认发送目标。
        // UDP connect不会进行TCP三次握手。
        if (::connect(socket_fd_,reinterpret_cast<const sockaddr*>(&destination),sizeof(destination)) < 0) 
        {
            std::cerr << "UDP connect failed: "<< std::strerror(errno) << '\n';
            close();
            return false;
        }

        sent_packets_ = 0;
        sent_bytes_ = 0;

        const int requested = 2 * 1024 * 1024;
        const bool buffer_set = ::setsockopt(socket_fd_, SOL_SOCKET, SO_SNDBUF,
                                            &requested, sizeof(requested)) == 0;
        int actual = 0;
        socklen_t size = sizeof(actual);
        const bool buffer_read = ::getsockopt(socket_fd_, SOL_SOCKET, SO_SNDBUF, &actual, &size) == 0;
        const int flags = ::fcntl(socket_fd_, F_GETFL);
        std::cout << "UDP RTP destination: " << destination_ip << ':'<< port << '\n';
        std::cout << "[PERF UDP] nonblocking="
                  << (flags < 0 ? "unknown" : ((flags & O_NONBLOCK) ? "yes" : "no"))
                  << " SO_SNDBUF=" << (buffer_read ? actual : -1)
                  << " bytes requested=" << requested << " setsockopt=" << (buffer_set ? "ok" : "failed") << '\n';

        return true;
    }

    bool UdpRtpSender::sendPacket(const std::uint8_t* data,std::size_t length)
    {
        bool retry_available = false;
        return sendDatagram(data, length, nullptr, false, retry_available);
    }

    bool UdpRtpSender::sendPacketAsync(const std::uint8_t* data, std::size_t length,
                                      perf::Session* profile, bool& retry_available) noexcept
    {
        return sendDatagram(data, length, profile, true, retry_available);
    }

    bool UdpRtpSender::sendDatagram(const std::uint8_t* data, std::size_t length,
                                   perf::Session* profile, bool asynchronous, bool& retry_available) noexcept
    {
        const auto count = [&](perf::Count counter)
        {
            if (profile) { profile->addAsync(counter); }
            else if (!asynchronous) { perf::add(counter); }
        };
        // 当前RTP打包器使用12字节Header+1200字节Payload。
        // 避免错误输入产生过大的UDP数据报。
        if (socket_fd_ < 0 || data == nullptr || length <= 12 || length > 1212)
        {
            count(perf::Count::RtpErrors);
            return false;
        }

        auto result = ::send(socket_fd_, data, length, 0);
        const auto would_block = [&]()
        {
            return result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK);
        };
        if (would_block())
        {
            count(perf::Count::RtpEagain);
            if (retry_available)
            {
                retry_available = false;
                pollfd fd{socket_fd_, POLLOUT, 0};
                const auto ready = ::poll(&fd, 1, 1);
                if (ready > 0 && (fd.revents & POLLOUT))
                {
                    result = ::send(socket_fd_, data, length, 0);
                    if (would_block()) { count(perf::Count::RtpEagain); }
                    if (would_block()) { count(perf::Count::RtpWouldBlock); }
                }
                else { count(perf::Count::RtpWouldBlock); }
            }
            else { count(perf::Count::RtpWouldBlock); }
        }
        if (result < 0 || static_cast<std::size_t>(result) != length)
        {
            count(perf::Count::RtpErrors);
            return false;
        }
        ++sent_packets_;
        count(perf::Count::RtpPackets);
        sent_bytes_ += length;
        return true;
    }

    void UdpRtpSender::close() noexcept
    {
        if (socket_fd_ >= 0) 
        {
            ::close(socket_fd_);
            socket_fd_ = -1;
        }
    }

} // namespace vision
