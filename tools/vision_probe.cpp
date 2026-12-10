
#include "camera/v4l2_capture.h"

#include <iostream>

int main(int argc, char* argv[])
{
    if (argc > 2) {
        std::cerr
            << "Usage: vision_probe [video-device]\n";
        return 2;
    }

    const char* device =
        argc == 2 ? argv[1] : "/dev/video-camera0";

    V4L2Capture camera(device);

    if (!camera.initialize()) {
        return 1;
    }

    std::cout << "V4L2 probe succeeded\n";

    return 0;
}
