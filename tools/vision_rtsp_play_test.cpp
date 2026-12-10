#include "stream/rtp_h264_packetizer.h"
#include "stream/rtp_start_clock.h"
#include "stream/rtsp_control_server.h"

#include <arpa/inet.h>
#include <array>
#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace
{
constexpr std::uint16_t server_port = 18555;
constexpr char uri[] = "rtsp://127.0.0.1:18555/live";
constexpr auto first_sequence = std::uint16_t{65535};
constexpr auto first_timestamp = std::uint32_t{321456};
constexpr std::uint8_t idr[] = {0, 0, 1, 0x67, 0x20, 0, 0, 1, 0x65, 0x80};

void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::cerr << message << '\n';
        std::abort();
    }
}

sockaddr_in loopback(std::uint16_t port)
{
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);
    return address;
}

std::string request(int fd, const std::string& data)
{
    check(::send(fd, data.data(), data.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(data.size()),
          "Cannot write RTSP request");
    std::string response;
    char buf[512];
    while (response.find("\r\n\r\n") == std::string::npos)
    {
        const auto n = ::recv(fd, buf, sizeof(buf), 0);
        check(n > 0, "Cannot read RTSP response");
        response.append(buf, static_cast<std::size_t>(n));
    }
    return response;
}

void checkPacket(int fd, std::uint16_t seq, std::uint32_t stamp)
{
    std::array<std::uint8_t, 1500> packet{};
    check(::recv(fd, packet.data(), packet.size(), 0) >= 12, "Missing RTP packet");
    check(((unsigned(packet[2]) << 8) | packet[3]) == seq, "RTP sequence does not match PLAY");
    const auto actual = (std::uint32_t(packet[4]) << 24) | (std::uint32_t(packet[5]) << 16) |
                        (std::uint32_t(packet[6]) << 8) | packet[7];
    check(actual == stamp, "RTP timestamp does not match PLAY");
}
}

void playAndStop(bool stop_while_playing)
{
    using namespace std::chrono_literals;
    vision::RtspControlServer server("v=0\r\n");
    vision::UdpRtpSender* sender = nullptr;
    std::promise<bool> listening;
    std::promise<void> sent_media;
    auto media_ready = sent_media.get_future();
    const int control = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    const int media = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    check(control >= 0 && media >= 0, "Cannot create loopback sockets");
    timeval timeout{1, 0};
    check(::setsockopt(control, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0 &&
          ::setsockopt(media, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0,
          "Cannot set loopback timeouts");

    std::uint16_t media_port = 24000;
    for (; media_port < 24100; media_port += 2)
    {
        const auto address = loopback(media_port);
        if (::bind(media, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0) { break; }
    }
    check(media_port < 24100, "Cannot bind loopback RTP port");
    server.setListenResultCallback([&](bool ok) { listening.set_value(ok); });
    server.setPlaybackHandlers(
        [&](vision::UdpRtpSender& socket, std::uint16_t& sequence, std::uint32_t& timestamp)
        {
            sender = &socket;
            sequence = first_sequence;
            timestamp = first_timestamp;
            return true;
        },
        [&] { sender = nullptr; },
        [&]
        {
            // The client waits for this callback before reading. The response
            // must already be in TCP before this callback is allowed to run.
            pollfd readable{control, POLLIN, 0};
            check(::poll(&readable, 1, 500) == 1 && (readable.revents & POLLIN),
                  "PLAY media started before the TCP response");
            vision::RtpH264Packetizer packetizer(first_sequence, 1, 96);
            vision::RtpStartClock clock(first_timestamp);
            check(clock.timestamp(10000) == first_timestamp &&
                  clock.timestamp(50000) == first_timestamp, "Skipped frame set RTP origin");
            std::string error;
            check(packetizer.packetizeAccessUnit(idr, sizeof(idr), clock.timestamp(50000),
                [&](const std::uint8_t* packet, std::size_t length)
                {
                    if (!sender->sendPacket(packet, length)) { return false; }
                    clock.accept(50000);
                    return true;
                }, error), "Cannot send synthetic IDR");
            check(clock.timestamp(70000) == first_timestamp + 1800, "Wrong 90 kHz RTP tick conversion");
            sent_media.set_value();
        });

    bool server_ok = false;
    std::thread worker([&] { server_ok = server.serveOne(server_port); });
    check(listening.get_future().get(), "RTSP test listener failed");
    const auto address = loopback(server_port);
    check(::connect(control, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0,
          "Cannot connect to RTSP test listener");
    const std::string track = std::string(uri) + "/trackID=0";
    const auto setup = request(control, "SETUP " + track + " RTSP/1.0\r\n"
        "cSeQ \t: \t007  \r\nTransport: RTP/AVP;unicast;client_port=" +
        std::to_string(media_port) + "-" + std::to_string(media_port + 1) + "\r\n\r\n");
    check(setup.find("CSeq: 007\r\n") != std::string::npos, "CSeq was not echoed");
    const auto session_at = setup.find("Session: ");
    check(session_at != std::string::npos, "SETUP did not create session");
    const auto begin = session_at + sizeof("Session: ") - 1;
    const auto session = setup.substr(begin, setup.find("\r\n", begin) - begin);

    const auto play = "PLAY " + std::string(uri) + " RTSP/1.0\r\n"
        "cseq:\t008 \r\nSession: " + session + "\r\n\r\n";
    check(::send(control, play.data(), play.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(play.size()),
          "Cannot send PLAY");
    check(media_ready.wait_for(1s) == std::future_status::ready, "PLAY did not enable media");
    const auto reply = request(control, "");
    check(reply.find("CSeq: 008\r\n") != std::string::npos &&
          reply.find("RTP-Info: url=" + track + ";seq=65535;rtptime=321456\r\n") != std::string::npos,
          "Wrong PLAY response headers");
    checkPacket(media, first_sequence, first_timestamp);
    checkPacket(media, 0, first_timestamp);
    const auto repeat = request(control, "PLAY " + std::string(uri) + " RTSP/1.0\r\n"
        "CSeq: 9\r\nSession: " + session + "\r\n\r\n");
    check(repeat.find("CSeq: 9\r\n") != std::string::npos, "Repeated PLAY failed");
    if (!stop_while_playing)
    {
        const auto teardown = request(control, "TEARDOWN " + std::string(uri) + " RTSP/1.0\r\n"
            "CSeq: 10\r\nSession: " + session + "\r\n\r\n");
        check(teardown.find("RTSP/1.0 200 OK\r\n") == 0, "TEARDOWN failed");
    }
    // Leave the PLAY connection open and let the server enter its read wait.
    std::this_thread::sleep_for(25ms);
    const auto stop_at = std::chrono::steady_clock::now();
    server.requestStop();
    worker.join();
    if (stop_while_playing)
    {
        const auto elapsed = std::chrono::steady_clock::now() - stop_at;
        std::cout << "RTSP PLAY stop: "
                  << std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count()
                  << " us" << std::endl;
        check(elapsed < 50ms, "Active PLAY did not stop within 50 ms");
    }
    check(server_ok && sender == nullptr, "Session did not close cleanly");
    ::close(media);
    ::close(control);
}

int main()
{
    playAndStop(false);
    playAndStop(true);
    std::cout << "RTSP PLAY and RTP first-packet tests passed\n";
}
