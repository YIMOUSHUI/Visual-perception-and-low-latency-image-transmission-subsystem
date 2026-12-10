#include "camera/v4l2_capture.h"
#include <cstddef>
#include <fstream>  // 仅测试程序负责将视频帧保存到文件
#include <iostream>

int main(int argc, char* argv[])
{
    // 必须指定NV12文件保存位置，避免意外覆盖其他文件
    if (argc != 2) 
    {
        std::cerr << "Usage: vision_capture_test <output.nv12>\n";
        return 2;
    }

    // 使用当前RK3576上已验证成功的ISP采集节点
    V4L2Capture camera("/dev/video-camera0");

    // 打开设备、查询格式、申请并映射Buffer
    if (!camera.initialize()) 
    {
        std::cerr << "Camera initialization failed\n";
        return 1;
    }

    // 测试程序自己决定如何处理视频帧。
    // 这里仍然采用采集120帧、只保存最后一帧的测试策略。
    constexpr unsigned int kFrameCount = 120;
    unsigned int received = 0;

    // Lambda表达式：每当Camera获取到一帧，就执行一次。
    // [&]表示按引用捕获当前作用域中的received、argv等变量。
    auto on_frame = [&](const VideoFrameView& frame) -> bool 
    {
        // 检查图像视图是否包含有效数据
        if (frame.data == nullptr || frame.size == 0) 
        {
            std::cerr << "Received invalid video frame\n";
            return false;
        }
        ++received;
        // 首帧打印元数据，便于检查底层接口传递是否正确
        if (received == 1)
        {
            std::cout << "Frame view: "<< frame.width 
                    << 'x' << frame.height
                    << ", stride=" << frame.stride
                    << ", size=" << frame.size
                    << '\n';
        }

        // 前119帧不写磁盘，只用于验证持续采集能力
        if (received != kFrameCount)
        {
            return true;
        }

        // 第120帧仍在本次同步回调中，可以安全访问frame.data
        std::ofstream out(argv[1],std::ios::binary | std::ios::trunc);

        if (!out) 
        {
            std::cerr << "Cannot create NV12 output file\n";
            return false;
        }

        // 输出紧密排列的NV12，供离线编码工具直接读取。
        const auto* data = reinterpret_cast<const char*>(frame.data);
        const std::size_t rows = static_cast<std::size_t>(frame.height) + frame.height / 2;
        if (frame.stride == frame.width)
        {
            out.write(data, static_cast<std::streamsize>(rows * frame.width));
        }
        else
        {
            for (std::size_t row = 0; row < rows && out; ++row)
            {
                out.write(data + row * frame.stride, frame.width);
            }
        }
        out.close();

        if (!out) 
        {
            std::cerr << "Failed to write NV12 frame\n";
            return false;
        }

        std::cout << "Saved NV12 frame: " << argv[1] << '\n';
        return true;
    };

    // Camera负责采集和Buffer归还；测试程序负责处理帧
    if (!camera.captureFrames(kFrameCount, on_frame))
    {
        std::cerr << "Camera capture failed\n";
        return 1;
    }


    std::cout << "Capture test passed\n";

    // camera离开作用域，析构函数自动释放资源
    return 0;
}
