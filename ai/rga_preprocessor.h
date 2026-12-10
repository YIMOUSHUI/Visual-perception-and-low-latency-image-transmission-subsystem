#pragma once

#include "ai/rgb_letterbox_buffers.h"
#include "camera/video_frame.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vision
{

enum class RgaInputPath { DmaBuf, VirtualAddrFallback, Failed };

class RgaPreprocessor final
{
public:
    RgaInputPath processNV12(const VideoFrameView& frame, RgbLetterboxBuffer& rgb,
                            LetterboxInfo& letterbox) const noexcept;

    // 同步完成NV12转换、等比例缩放和填充
    // 成功返回后，rgb中存放640x640 RGB888图像
    bool processNV12(
        const std::uint8_t* nv12,
        std::size_t bytes,
        int width,
        int height,
        int stride,
        std::vector<std::uint8_t>& rgb,
        LetterboxInfo& letterbox,
        std::string& error
    ) const;

private:
    RgaInputPath convert(const VideoFrameView& frame, std::uint8_t* rgb,
                         const LetterboxInfo& letterbox, std::uint64_t required_bytes) const noexcept;
    mutable bool fallback_warned_ = false;
};

}
