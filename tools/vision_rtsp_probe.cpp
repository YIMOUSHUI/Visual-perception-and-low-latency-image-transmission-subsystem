
#include "stream/rtsp_control_server.h"
#include "stream/h264_annexb.h"
#include "stream/live_rtp_streamer.h"
#include "camera/video_frame.h"
#include "ai/live_ai_worker.h"
#include "tools/launch_options.h"
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

namespace {

// Base64编码，用于SDP的sprop-parameter-sets。
// 输入为不包含Annex-B起始码的完整NALU。
std::string base64(
    const std::uint8_t* data,
    std::size_t length)
{
    static constexpr char table[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
        "abcdefghijklmnopqrstuvwxyz"
        "0123456789+/";

    std::string output;

    for (std::size_t i = 0; i < length; i += 3) {
        const std::uint32_t value =
            (std::uint32_t(data[i]) << 16) |
            (i + 1 < length
                ? std::uint32_t(data[i + 1]) << 8 : 0) |
            (i + 2 < length
                ? std::uint32_t(data[i + 2]) : 0);

        output += table[(value >> 18) & 63];
        output += table[(value >> 12) & 63];
        output += (i + 1 < length)
            ? table[(value >> 6) & 63] : '=';
        output += (i + 2 < length)
            ? table[value & 63] : '=';
    }

    return output;
}

} // namespace

int main(int argc, char* argv[])
{
    vision::tools::LaunchOptions launch;
    const auto status = vision::tools::parseLaunchOptions(argc, argv, launch);
    if (status != vision::tools::LaunchStatus::Ready)
    {
        return status == vision::tools::LaunchStatus::Help ? 0 : 2;
    }

    // 1. 读取已验证的单帧H.264文件。
    std::ifstream input(
        launch.sdp_h264_file, std::ios::binary | std::ios::ate
    );

    if (!input) {
        std::cerr << "Cannot open H.264 file: " << launch.sdp_h264_file << '\n';
        return 1;
    }

    const std::streamoff file_size = input.tellg();

    if (file_size <= 0 ||
        file_size > 8LL * 1024 * 1024) {

        std::cerr << "Invalid H.264 file size\n";
        return 1;
    }

    std::vector<std::uint8_t> bytes(
        static_cast<std::size_t>(file_size)
    );

    input.seekg(0);

    if (!input.read(
        reinterpret_cast<char*>(bytes.data()),
        static_cast<std::streamsize>(bytes.size()))) {

        std::cerr << "Cannot read H.264 file\n";
        return 1;
    }

    // 2. 从真实码流中解析SPS和PPS。
    std::vector<vision::H264NaluView> nalus;
    std::string error;

    if (!vision::splitAnnexB(
        bytes.data(), bytes.size(), nalus, error
    )) {
        std::cerr << error << '\n';
        return 1;
    }

    const vision::H264NaluView* sps = nullptr;
    const vision::H264NaluView* pps = nullptr;

    for (const auto& nalu : nalus) {
        if (nalu.type == 7 && sps == nullptr) {
            sps = &nalu;
        }

        if (nalu.type == 8 && pps == nullptr) {
            pps = &nalu;
        }
    }

    if (sps == nullptr || pps == nullptr || sps->size < 4) {
        std::cerr << "SPS/PPS missing or invalid\n";
        return 1;
    }

    // 3. SPS头之后的三个字节组成profile-level-id。
    std::ostringstream profile;

    profile << std::hex << std::setfill('0');

    for (std::size_t i = 1; i <= 3; ++i) {
        profile << std::setw(2)
                << static_cast<unsigned>(sps->data[i]);
    }

    // 4. 构造SDP。
    std::ostringstream sdp;

    sdp
        << "v=0\r\n"
        << "o=- 0 0 IN IP4 0.0.0.0\r\n"
        << "s=RK3576 Vision\r\n"
        << "t=0 0\r\n"
        << "a=control:*\r\n"
        << "m=video 0 RTP/AVP 96\r\n"
        << "c=IN IP4 0.0.0.0\r\n"
        << "a=rtpmap:96 H264/90000\r\n"
        << "a=fmtp:96 packetization-mode=1"
        << ";profile-level-id=" << profile.str()
        << ";sprop-parameter-sets="
        << base64(sps->data, sps->size)
        << ','
        << base64(pps->data, pps->size)
        << "\r\n"
        << "a=control:trackID=0\r\n";

    // 5. 启动单客户端RTSP控制服务。
    // 实际视频业务模块，负责Camera→MPP→RTP的持续处理。
    // AI对象先创建，保证生命周期长于视频流。
    vision::LiveAiWorker ai_worker;
    vision::LiveRtpStreamer streamer;

    streamer.setFrameTap(
        [&ai_worker](const vision::V4L2FrameLease& lease)
        {
            ai_worker.submit(lease.retain());
        }
    );
    ai_worker.setInferenceCallback(
        [](std::uint64_t inference_id, std::uint32_t sequence, int, int,
           const std::vector<vision::PersonBox>& boxes)
        {
            if (inference_id % 30 != 0)
            {
                return;
            }

            std::cout
                << "[OSD SNAPSHOT] frame=" << sequence
                << ", persons=" << boxes.size() << '\n';

            for (const auto& box : boxes)
            {
                std::cout
                    << "  person"
                    << " x1=" << box.left
                    << " y1=" << box.top
                    << " x2=" << box.right
                    << " y2=" << box.bottom
                    << " score=" << box.confidence
                    << '\n';
            }
        }
    );

    // P4.5.2：每个视频帧编码前读取最新人员检测框。
    streamer.setOsdMode(vision::configuredOsdMode());
    streamer.setOverlayProvider([&ai_worker](vision::PersonSnapshot& persons)
    {
        ai_worker.copyLatestPersons(persons);
    });

    // RTSP控制模块，只处理客户端请求和Session。
    vision::RtspControlServer server(sdp.str());

    // 通过回调连接控制层和视频层。
    server.setPlaybackHandlers(

        // 收到PLAY：启动视频工作线程。
        [&](vision::UdpRtpSender& sender,std::uint16_t& sequence,std::uint32_t& timestamp) -> bool 
        {
            // 先准备AI，再启动唯一的视频采集实例。
            if (!ai_worker.start(launch.model_file.c_str()))
            {
                std::cerr << "AI startup failed\n";
                return false;
            }

            if (!streamer.start(sender, sequence, timestamp))
            {
                ai_worker.stop();
                return false;
            }

            return true;
        },

        // 收到TEARDOWN或TCP断开：停止视频工作线程。
        [&]() 
        {
            streamer.stopCapture();
            ai_worker.stop();
            streamer.stop();
        },
        [&]()
        {
            streamer.startPlayback();
        }
    );

    // RTSP控制层通过回调查询视频工作线程是否异常退出
    server.setPlaybackFailureCheck([&streamer]()
    {
        return streamer.hasFailed();
    });

    // 继续使用已经验证的RTSP TCP监听功能。
    return server.serveOne(launch.rtsp_port) ? 0 : 1;
}
