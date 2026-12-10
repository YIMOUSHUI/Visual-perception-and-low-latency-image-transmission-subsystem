#pragma once

#include <atomic>
#include <functional>
#include <cstdint>
#include <string>

#include "stream/udp_rtp_sender.h"
#include "camera/capture_stop_event.h"

namespace vision 
{

    // P3.3.1：最小RTSP控制服务端。
    // 当前仅支持一个TCP客户端，以及OPTIONS和DESCRIBE。
    // 暂不负责实际RTP发送。
    class RtspControlServer final {
    public:
        explicit RtspControlServer(std::string sdp);

        // 监听指定TCP端口，处理一个客户端连接。
        // 客户端断开后返回。
        bool serveOne(std::uint16_t port);
    
        // 从其他线程请求RTSP服务停止。
        // 不直接关闭其他线程正在使用的Socket。
        void requestStop() noexcept;

        // 只允许在serveOne()已经退出后调用。
        // 用于下一次重新启动服务。
        void resetStop() noexcept;

        // RTSP监听结果通知。
        // true：bind/listen成功；false：监听建立失败。
        using ListenResultCallback = std::function<void(bool)>;

        void setListenResultCallback(ListenResultCallback callback);

        // PLAY回调：
        // 准备视频会话，返回首个RTP包的序列号和时间戳。
        using PlayHandler = std::function<bool(UdpRtpSender&,std::uint16_t&,std::uint32_t&)>;

        // 设置播放启动和停止处理函数。
        void setPlaybackHandlers(
            PlayHandler on_play,
            std::function<void()> on_stop,
            std::function<void()> on_play_response_sent = {}
        );

        // 注册工作线程故障检查函数
        void setPlaybackFailureCheck(std::function<bool()> is_failed);

    private:
        // 根据RTSP请求生成响应。
        std::string handleRequest(const std::string& request);

        std::string sdp_;

        // 当前RTSP TCP客户端的IPv4地址。
        // 来自accept()获取的实际对端地址。
        std::string peer_ip_;

        // 会话是否已经通过SETUP建立。
        bool session_ready_ = false;

        // 会话标识，用于后续PLAY、TEARDOWN请求校验。
        std::string session_id_;

        // 客户端协商的RTP接收端口。
        std::uint16_t client_rtp_port_ = 0;

        // 会话关联的UDP发送Socket。
        // 当前只准备RTP发送端，RTCP后续完善。
        UdpRtpSender rtp_sender_;

        // 统一停止视频、关闭UDP并清理Session。
        // TEARDOWN、TCP断开以及错误退出均可调用。
        void releaseSession() noexcept;

        PlayHandler on_play_;
        std::function<void()> on_stop_;
        std::function<void()> on_play_response_sent_;

        // 回调返回true表示视频工作线程已经异常退出
        std::function<bool()> on_playback_failed_;

        bool playing_ = false;
        // RTSP服务停止请求。
        // 网关控制线程写入，RTSP服务线程读取。
        std::atomic<bool> stop_requested_{false};
        CaptureStopEvent stop_event_;
        ListenResultCallback on_listen_result_;
    };

} // namespace vision
