
#include "encoder/mpp_encoder.h"

#include <iostream>

int main()
{
    // 由C++对象统一管理MPP硬件编码器资源
    MppEncoder encoder;

    // 显式配置1080P60 H.264编码器
    EncoderConfig config{};
    config.width = 1920;
    config.height = 1080;
    config.hor_stride = 1920;
    config.ver_stride = 1080;
    config.fps = 60;
    config.bitrate = 8000000;
    config.gop = 60;

    if (!encoder.initialize(config)) 
    {
        std::cerr << "MPP encoder probe failed\n";
        return 1;
    }

    std::cout << "MPP encoder probe passed\n";

    // main退出时析构encoder，自动调用mpp_destroy()
    return 0;
}
