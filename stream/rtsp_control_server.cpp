
#include "stream/rtsp_control_server.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>
#include <iomanip>    // 格式化Session ID
#include <random>     // 生成测试阶段的随机Session ID
#include <chrono>
#include <poll.h>

namespace vision 
{
    namespace 
    {
        // 自动关闭Socket，避免异常路径遗留文件描述符。
        struct SocketGuard 
        {
            int fd = -1;

            ~SocketGuard() 
            {
                if (fd >= 0) 
                {
                    ::close(fd);
                }
            }
        };

        // 作用域退出时执行清理函数。
        // 即使中途return，也能自动调用。
        struct ScopeCleanup 
        {
            std::function<void()> fn;
            ~ScopeCleanup() 
            {
                if (fn) 
                {
                    fn();
                }
            }
        };

        enum class SocketWait { Ready, Timeout, Stopped, Retry, Error };

        SocketWait waitSocket(int fd, short events, int stop_fd, int timeout_ms) noexcept
        {
            pollfd fds[]{{fd, events, 0}, {stop_fd, POLLIN, 0}};
            const auto result = ::poll(fds, 2, timeout_ms);
            if (result == 0) { return SocketWait::Timeout; }
            if (result < 0) { return errno == EINTR ? SocketWait::Retry : SocketWait::Error; }
            if (fds[1].revents & POLLIN) { return SocketWait::Stopped; }
            if ((fds[0].revents | fds[1].revents) & (POLLERR | POLLNVAL)) { return SocketWait::Error; }
            if (fds[0].revents & (events | POLLHUP)) { return SocketWait::Ready; }
            return SocketWait::Error;
        }

        bool sendAll(int fd, int stop_fd, const std::string& data)
        {
            using Clock = std::chrono::steady_clock;
            const auto deadline = Clock::now() + std::chrono::seconds(1);
            std::size_t sent = 0;
            while (sent < data.size())
            {
                const auto remaining = deadline - Clock::now();
                if (remaining <= Clock::duration::zero()) { return false; }
                const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count();
                const auto ready = waitSocket(fd, POLLOUT, stop_fd, static_cast<int>(ms + 1));
                if (ready == SocketWait::Retry) { continue; }
                if (ready != SocketWait::Ready) { return false; }

                const auto n = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
                if (n > 0) { sent += static_cast<std::size_t>(n); }
                else if (n == 0 || (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK))
                {
                    return false;
                }
            }
            return true;
        }

        // 提取RTSP头字段。
        // 本阶段仅用于CSeq、Content-Length等简单字段。
        std::string headerValue(const std::string& request,const std::string& name)
        {
            std::istringstream stream(request);
            std::string line;

            std::getline(stream, line); // 跳过请求行

            while (std::getline(stream, line)) 
            {
                if (!line.empty() && line.back() == '\r') 
                {
                    line.pop_back();
                }

                if (line.empty()) 
                {
                    break;
                }

                const auto colon = line.find(':');
                if (colon == std::string::npos) 
                {
                    continue;
                }

                std::string key = line.substr(0, colon);
                const auto key_last = key.find_last_not_of(" \t");
                if (key_last == std::string::npos) { continue; }
                key.resize(key_last + 1);

                // 头字段名称不区分大小写
                for (char& ch : key) 
                {
                    if (ch >= 'A' && ch <= 'Z') 
                    {
                        ch = static_cast<char>(ch + 32);
                    }
                }

                if (key != name) 
                {
                    continue;
                }

                std::string value = line.substr(colon + 1);

                const auto first = value.find_first_not_of(" \t");
                if (first == std::string::npos) 
                {
                    return "";
                }

                const auto last = value.find_last_not_of(" \t");
                return value.substr(first, last - first + 1);
            }

            return "";
        }

        // 构造RTSP响应，统一计算Content-Length。
        std::string response(int code,const std::string& reason,const std::string& cseq,const std::string& extra,const std::string& body = "")
        {
            std::ostringstream out;

            out << "RTSP/1.0 " << code << ' ' << reason << "\r\n";

            if (!cseq.empty()) 
            {
                out << "CSeq: " << cseq << "\r\n";
            }

            out << "Server: RK3576-Vision/0.1\r\n";
            out << extra;
            out << "Content-Length: " << body.size() << "\r\n";
            out << "\r\n";
            out << body;

            return out.str();
        }

        // 解析本阶段支持的UDP Transport参数。
        // 仅接受单播RTP/AVP和连续的RTP/RTCP端口对。
        bool parseUdpTransport(const std::string& transport,std::uint16_t& rtp_port)
        {
            std::istringstream stream(transport);
            std::string token;

            // Transport第一个字段表示传输方式。
            if (!std::getline(stream, token, ';') ||(token != "RTP/AVP" &&token != "RTP/AVP/UDP")) 
            {
                return false;
            }

            bool unicast = false;
            bool has_ports = false;

            while (std::getline(stream, token, ';')) 
            {
                const auto first = token.find_first_not_of(" \t");

                if (first == std::string::npos) 
                {
                    continue;
                }

                const auto last = token.find_last_not_of(" \t");
                token = token.substr(first, last - first + 1);

                if (token == "unicast") 
                {
                    unicast = true;
                    continue;
                }

                if (token == "multicast" || token.rfind("interleaved=", 0) == 0) 
                {
                    return false;
                }

                if (token.rfind("client_port=", 0) != 0) 
                {
                    continue;
                }

                // 例如：client_port=5004-5005
                const std::string ports = token.substr(12);
                const auto dash = ports.find('-');

                if (dash == std::string::npos || has_ports) 
                {
                    return false;
                }

                try 
                {
                    std::size_t used1 = 0;
                    std::size_t used2 = 0;

                    const std::string first_port = ports.substr(0, dash);

                    const std::string second_port = ports.substr(dash + 1);

                    const auto p1 = std::stoul(first_port, &used1, 10);

                    const auto p2 = std::stoul(second_port, &used2, 10);

                    // 完整解析、非零、连续、偶数起始端口。
                    if (used1 != first_port.size() || used2 != second_port.size() ||
                        p1 == 0 || p1 > 65534 || p1 % 2 != 0 || p2 != p1 + 1) 
                    {
                        return false;
                    }

                    rtp_port = static_cast<std::uint16_t>(p1);
                    has_ports = true;

                } 
                catch (const std::exception&) 
                {
                    return false;
                }
            }

            return unicast && has_ports;
        }

        // 为每次SETUP生成不同的会话标识。
        // 当前单客户端测试使用标准库随机数；
        // 产品版本还应考虑不可预测性和会话有效期。
        std::string createSessionId()
        {
            std::random_device random;

            const std::uint64_t value = (static_cast<std::uint64_t>(random()) << 32) | random();

            std::ostringstream out;
            out << std::hex << std::setw(16) << std::setfill('0') << value;

            return out.str();
        }

    } // namespace

    
    RtspControlServer::RtspControlServer(std::string sdp)
        : sdp_(std::move(sdp))
    {
        stop_event_.prepare();
    }

    void RtspControlServer::requestStop() noexcept
    {
        stop_requested_.store(
            true,
            std::memory_order_release
        );
        stop_event_.signal();
    }

    void RtspControlServer::resetStop() noexcept
    {
        // 前一次serveOne()必须已经退出。
        stop_event_.prepare();
        stop_requested_.store(
            false,
            std::memory_order_release
        );
    }

    void RtspControlServer::setPlaybackHandlers(PlayHandler on_play, std::function<void()> on_stop,
                                                std::function<void()> on_play_response_sent)
    {
        on_play_ = std::move(on_play);
        on_stop_ = std::move(on_stop);
        on_play_response_sent_ = std::move(on_play_response_sent);
    }

    void RtspControlServer::setPlaybackFailureCheck(std::function<bool()> is_failed)
    {
        on_playback_failed_ = std::move(is_failed);
    }

    void RtspControlServer::setListenResultCallback(ListenResultCallback callback)
    {
        on_listen_result_ = std::move(callback);
    }

    void RtspControlServer::releaseSession() noexcept
    {
        // 先停止视频线程，防止它继续操作UDP Socket。
        if (playing_ && on_stop_) 
        {
            try 
            {
                on_stop_();
            } 
            catch (...) 
            {
                std::cerr << "Playback stop callback failed\n";
            }
        }

        playing_ = false;

        // 确认视频线程退出后，再释放UDP发送资源。
        rtp_sender_.close();

        session_ready_ = false;
        session_id_.clear();
        client_rtp_port_ = 0;
    }

    std::string RtspControlServer::handleRequest(const std::string& request)
    {
        std::istringstream input(request);
        std::string method;
        std::string uri;
        std::string version;

        input >> method >> uri >> version;

        const std::string cseq = headerValue(request, "cseq");

        if (version != "RTSP/1.0" ||method.empty() || cseq.empty()) 
        {
            return response(400, "Bad Request", cseq, "");
        }

        // 当前测试不接受携带请求体的RTSP消息。
        const std::string content_length = headerValue(request, "content-length");

        if (!content_length.empty() && content_length != "0") 
        {
            return response(400, "Bad Request", cseq, "");
        }

        // OPTIONS：告诉客户端当前支持哪些RTSP方法。
        if (method == "OPTIONS") 
        {
            return response(200, "OK", cseq,"Public: OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN, GET_PARAMETER\r\n");
        }

        // DESCRIBE：返回H.264 SDP媒体描述。
        if (method == "DESCRIBE") 
        {
            // 本阶段仅对/live路径提供媒体描述。
            if (uri.rfind("rtsp://", 0) != 0 ||uri.size() < 5 ||uri.substr(uri.size() - 5) != "/live") 
            {
                return response(404, "Not Found", cseq, "");
            }

            return response(200,"OK",cseq,"Content-Type: application/sdp\r\n""Content-Base: " + uri + "/\r\n",sdp_);
        }

        // SETUP：协商UDP接收端口、创建媒体会话。
        if (method == "SETUP") 
        {
            // 当前SDP的媒体轨道是/live/trackID=0。
            // 不能直接把DESCRIBE使用的/live当作轨道地址。
            if (uri.rfind("rtsp://", 0) != 0) 
            {
                return response(404, "Not Found", cseq, "");
            }

            const auto path_pos = uri.find('/', 7);
            if (path_pos == std::string::npos || uri.substr(path_pos) != "/live/trackID=0") 
            {
                return response(404, "Not Found", cseq, "");
            }

            // 当前仅支持单媒体轨道、单次SETUP。
            if (session_ready_) 
            {
                return response(455, "Method Not Valid In This State",cseq, "");
            }

            // 读取客户端Transport请求头。
            const std::string transport = headerValue(request, "transport");

            std::uint16_t requested_port = 0;

            if (!parseUdpTransport(transport, requested_port)) 
            {
                return response(461, "Unsupported Transport", cseq, "");
            }

            // 创建真正的UDP发送Socket。
            // 这里的connect是UDP connect，不执行TCP三次握手。
            if (!rtp_sender_.open(peer_ip_, requested_port)) 
            {
                return response(500, "Internal Server Error", cseq, "");
            }

            // UDP发送资源创建成功后，再建立RTSP Session。
            session_id_ = createSessionId();
            client_rtp_port_ = requested_port;
            session_ready_ = true;

            std::cout
                << "RTSP SETUP: peer=" << peer_ip_
                << ", RTP port=" << client_rtp_port_
                << ", session=" << session_id_ << '\n';

            const std::string extra =
                "Session: " + session_id_ + "\r\n" +
                "Transport: RTP/AVP;unicast;client_port=" +
                std::to_string(client_rtp_port_) + "-" +
                std::to_string(client_rtp_port_ + 1) + "\r\n";

            return response(200, "OK", cseq, extra);
        }

        // PLAY：在已经SETUP的会话上启动实时视频发送。
        if (method == "PLAY") 
        {

            // 客户端必须携带SETUP返回的正确Session ID。
            const std::string requested_session = headerValue(request, "session");

            if (!session_ready_ || requested_session != session_id_) 
            {
                return response(
                    454, "Session Not Found", cseq, ""
                );
            }

            // 当前仅接受本路视频的聚合控制地址或轨道地址。
            const auto path_pos = uri.find('/', 7);

            if (uri.rfind("rtsp://", 0) != 0 || path_pos == std::string::npos) 
            {
                return response(404, "Not Found", cseq, "");
            }

            const std::string path = uri.substr(path_pos);

            // 允许客户端使用带或不带末尾斜杠的聚合控制地址。
            // /live/ 是SDP中的Content-Base所对应的资源路径。
            if (path != "/live" && path != "/live/" && path != "/live/trackID=0")
            {
                std::cerr << "Unsupported PLAY URI: " << uri << '\n';
                return response(404, "Not Found", cseq, "");
            }

            // 如果已经在播放，不重复创建视频工作线程。
            if (playing_) 
            {
                return response(200, "OK", cseq,"Session: " + session_id_ + "\r\n");
            }

            // 没有绑定实际视频模块时，仍明确返回未实现。
            if (!on_play_) 
            {
                return response(501, "Not Implemented", cseq, "");
            }

            std::uint16_t initial_sequence = 0;
            std::uint32_t initial_timestamp = 0;

            // 调用上层回调，初始化Camera/Encoder并启动视频线程。
            if (!on_play_(rtp_sender_,initial_sequence,initial_timestamp)) 
            {
                return response(500, "Internal Server Error", cseq, "");
            }

            playing_ = true;

            // RTP-Info必须指向真正的视频轨道。
            std::string track_uri = uri;

            if (path == "/live")
            {
                track_uri += "/trackID=0";
            }
            else if (path == "/live/")
            {
                track_uri += "trackID=0";
            }

            // RTP-Info提供第一包的序列号和时间戳。
            const std::string extra =
                "Session: " + session_id_ + "\r\n" +
                "RTP-Info: url=" + track_uri +
                ";seq=" + std::to_string(initial_sequence) +
                ";rtptime=" + std::to_string(initial_timestamp) +
                "\r\n";

            std::cout << "RTSP PLAY prepared: seq=" << initial_sequence
                      << " rtptime=" << initial_timestamp << '\n';

            return response(200, "OK", cseq, extra);
        }

        // 客户端播放期间的简单会话保活请求。
        if (method == "GET_PARAMETER") 
        {
            const std::string requested_session = headerValue(request, "session");

            if (!session_ready_ || requested_session != session_id_) 
            {
                return response(454, "Session Not Found", cseq, "");
            }

            return response(200, "OK", cseq,"Session: " + session_id_ + "\r\n");
        }

        // TEARDOWN：校验Session，释放媒体会话。
        if (method == "TEARDOWN") 
        {
            const std::string requested_session = headerValue(request, "session");

            if (!session_ready_ || requested_session != session_id_) 
            {
                return response(454, "Session Not Found", cseq, "");
            }

            const std::string old_session = session_id_;

            // 统一停止视频工作线程并释放Session资源
            releaseSession();

            std::cout << "RTSP session released: " << old_session << '\n';

            return response(200, "OK", cseq,"Session: " + old_session + "\r\n");
        }

        return response(501, "Not Implemented", cseq, "");
    }

    bool RtspControlServer::serveOne(std::uint16_t port)
    {
        // 通知VisionManager监听建立结果。
        const auto reportListen = [this](bool success)
        {
            if (on_listen_result_)
            {
                on_listen_result_(success);
            }
        };

        if (port == 0 || sdp_.empty() || stop_event_.fd() < 0)
        {
            reportListen(false);
            return false;
        }

        SocketGuard listener;

        listener.fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);

        if (listener.fd < 0)
        {
            std::cerr << "RTSP socket failed\n";

            reportListen(false);
            return false;
        }

        const int reuse = 1;

        ::setsockopt(listener.fd, SOL_SOCKET, SO_REUSEADDR,&reuse, sizeof(reuse));

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        address.sin_port = htons(port);

        if (::bind(listener.fd,reinterpret_cast<sockaddr*>(&address),sizeof(address)) != 0 ||::listen(listener.fd, 1) != 0) 
        {
            std::cerr << "RTSP bind/listen failed: "<< std::strerror(errno) << '\n';
            reportListen(false);
            return false;
        }
        
        // TCP监听已经成功建立，现在才能通知管理线程。
        reportListen(true);
        std::cout << "RTSP listening on TCP port "<< port << std::endl;

        
        // 外层循环：一个客户端断开后继续等待下一个客户端。
        std::cout << "RTSP waiting for next client\n";

        while (!stop_requested_.load(std::memory_order_acquire))
        {
            const auto ready = waitSocket(listener.fd, POLLIN, stop_event_.fd(), -1);
            if (ready == SocketWait::Stopped) { break; }
            if (ready == SocketWait::Retry) { continue; }
            if (ready != SocketWait::Ready)
            {
                std::cerr << "RTSP listener poll failed\n";
                return false;
            }

            // 只有监听Socket可读时才接受新客户端。
            SocketGuard client;

            sockaddr_in peer_address{};
            socklen_t peer_length = sizeof(peer_address);

            client.fd = ::accept4(listener.fd, reinterpret_cast<sockaddr*>(&peer_address), &peer_length,
                                  SOCK_NONBLOCK | SOCK_CLOEXEC);

            if (client.fd < 0)
            {
                // 被信号打断时，重新等待客户端，不退出服务端
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    continue;
                }

                std::cerr << "RTSP accept failed: " << std::strerror(errno) << '\n';
                return false;
            }

            // 把网络地址转换为可读IPv4字符串。
            char address_text[INET_ADDRSTRLEN]{};
            if (::inet_ntop(AF_INET,&peer_address.sin_addr,address_text,sizeof(address_text)) == nullptr) 
            {
                std::cerr << "Cannot parse RTSP peer address\n";
                return false;
            }

            peer_ip_ = address_text;
            std::cout << "RTSP peer IP: " << peer_ip_ << '\n';

            std::cout << "RTSP client connected" << std::endl;

            ScopeCleanup session_cleanup{
                [this]() {
                    releaseSession();
                    peer_ip_.clear();
                }
            };

            std::string pending;
            char buffer[4096];

            // 初始化最近一次RTSP请求的时间。
            auto last_request_time = std::chrono::steady_clock::now();

            while (!stop_requested_.load(std::memory_order_acquire))
            {
                // ① 视频工作线程是否异常退出？
                if (playing_ && on_playback_failed_ && on_playback_failed_())
                {
                    std::cerr << "Live RTP worker failed; closing RTSP session\n";
                    break;
                }

                // ② 尚未播放时，客户端空闲超过120秒则结束本次连接
                if (!playing_ && std::chrono::steady_clock::now() - last_request_time > std::chrono::seconds(120))
                {
                    std::cout << "RTSP idle client timeout\n";
                    break;
                }

                // ③ 继续处理已有TCP接收缓冲区
                const auto end = pending.find("\r\n\r\n");

                if (end != std::string::npos) 
                {
                    const std::string request = pending.substr(0, end + 4);

                    pending.erase(0, end + 4);
                    // 已经收到一条完整RTSP请求，更新最近活动时间
                    last_request_time = std::chrono::steady_clock::now();

                    // 从请求首行提取RTSP方法和目标URI。
                    std::istringstream first(request);
                    std::string method;
                    std::string request_uri;

                    first >> method >> request_uri;

                    // 记录客户端实际发送的请求地址。
                    std::cout << "RTSP request: " << method
                            << " URI=" << request_uri << '\n';

                    const bool was_playing = playing_;
                    const std::string reply = handleRequest(request);

                    // 记录服务端实际返回的状态码。
                    // 例如RTSP/1.0 200 OK或RTSP/1.0 404 Not Found。
                    const std::size_t status_end = reply.find("\r\n");

                    std::cout << "RTSP response: "
                            << reply.substr(0, status_end) << '\n';

                    // TCP响应发送失败：结束当前客户端连接
                    if (!sendAll(client.fd, stop_event_.fd(), reply))
                    {
                        if (!stop_requested_.load()) { std::cerr << "RTSP send response failed\n"; }
                        break;
                    }
                    if (!was_playing && playing_ && !stop_requested_.load() && on_play_response_sent_)
                    {
                        on_play_response_sent_();
                    }

                    // 只有TEARDOWN成功时，才主动结束当前客户端连接
                    if (method == "TEARDOWN" && reply.rfind("RTSP/1.0 200 OK", 0) == 0)
                    {
                        std::cout << "RTSP client session finished\n";
                        break;
                    }

                    // 普通请求处理完成，继续等待当前客户端的下一条RTSP请求
                    continue;
                }

                if (pending.size() > 16384) 
                {
                    std::cerr << "RTSP request too large\n";
                    return false;
                }

                // The timeout is only for health and idle checks. The eventfd wakes stop immediately.
                const auto ready_to_read = waitSocket(client.fd, POLLIN, stop_event_.fd(), 1000);
                if (ready_to_read == SocketWait::Stopped) { break; }
                if (ready_to_read == SocketWait::Retry || ready_to_read == SocketWait::Timeout) { continue; }
                if (ready_to_read != SocketWait::Ready)
                {
                    std::cerr << "RTSP client poll failed\n";
                    break;
                }

                const ssize_t n =::recv(client.fd, buffer, sizeof(buffer), 0);

                if (n > 0) 
                {
                    pending.append(buffer, static_cast<std::size_t>(n));
                } 
                else if (n == 0) 
                {
                    std::cout << "RTSP client disconnected\n";
                    break;
                } 
                else if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    // EINTR：系统调用被信号中断
                    // EAGAIN/EWOULDBLOCK：当前无数据，继续等待可读
                    // 都不代表客户端连接已经失败
                    continue;
                }
               
                else
                {
                    std::cerr
                        << "RTSP recv failed: "
                        << std::strerror(errno) << '\n';
                    break;
                }
            }
        }

        // 正常收到停止请求后，退出服务。
        // SocketGuard负责关闭监听Socket；
        // ScopeCleanup负责清理仍在运行的RTSP Session。
        std::cout << "RTSP service stopped" << std::endl;
        return true;
    }

} // namespace vision
