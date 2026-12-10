#include "ai/rga_preprocessor.h"

#include <array>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

// 将RGB888写成标准24位BMP，仅用于离线验收
bool writeBmp(const std::string& path, const std::vector<std::uint8_t>& rgb)
{
    constexpr std::uint32_t width = 640;
    constexpr std::uint32_t height = 640;
    constexpr std::uint32_t pixel_bytes = width * height * 3;

    if (rgb.size() != pixel_bytes)
    {
        return false;
    }

    std::ofstream output(path, std::ios::binary);

    if (!output)
    {
        return false;
    }

    std::array<std::uint8_t, 54> header{};

    header[0] = 'B';
    header[1] = 'M';

    const auto put32 = [&](std::size_t offset, std::uint32_t value)
    {
        for (int i = 0; i < 4; ++i)
        {
            header[offset + i] = static_cast<std::uint8_t>(value >> (8 * i));
        }
    };

    put32(2, 54 + pixel_bytes);
    put32(10, 54);
    put32(14, 40);
    put32(18, width);
    put32(22, height);

    header[26] = 1;
    header[28] = 24;

    put32(34, pixel_bytes);

    output.write(
        reinterpret_cast<const char*>(header.data()),
        header.size()
    );

    // BMP按BGR顺序、从下往上存储像素
    std::array<std::uint8_t, width * 3> bgr_row{};

    for (int y = static_cast<int>(height) - 1; y >= 0; --y)
    {
        for (std::uint32_t x = 0; x < width; ++x)
        {
            const std::size_t i =
                (static_cast<std::size_t>(y) * width + x) * 3;

            bgr_row[x * 3 + 0] = rgb[i + 2];
            bgr_row[x * 3 + 1] = rgb[i + 1];
            bgr_row[x * 3 + 2] = rgb[i + 0];
        }

        output.write(
            reinterpret_cast<const char*>(bgr_row.data()),
            bgr_row.size()
        );
    }

    return output.good();
}

int main(int argc, char** argv)
{
    if (argc != 3)
    {
        std::cerr
            << "Usage: vision_rga_preprocess_test <input.nv12> <output.bmp>\n";
        return 2;
    }

    std::ifstream input(argv[1], std::ios::binary);

    if (!input)
    {
        std::cerr << "Cannot open NV12 input\n";
        return 1;
    }

    std::vector<std::uint8_t> nv12(
        (std::istreambuf_iterator<char>(input)),
        std::istreambuf_iterator<char>()
    );

    constexpr int source_width = 1920;
    constexpr int source_height = 1080;
    constexpr int source_stride = 1920;
    constexpr std::size_t expected_bytes = 3110400;

    if (nv12.size() != expected_bytes)
    {
        std::cerr << "Invalid NV12 size: " << nv12.size() << '\n';
        return 1;
    }

    vision::RgaPreprocessor preprocessor;
    vision::LetterboxInfo info;

    std::vector<std::uint8_t> rgb;
    std::string error;

    if (!preprocessor.processNV12(
        nv12.data(),
        nv12.size(),
        source_width,
        source_height,
        source_stride,
        rgb,
        info,
        error
    ))
    {
        std::cerr << error << '\n';
        return 1;
    }

    if (!writeBmp(argv[2], rgb))
    {
        std::cerr << "Failed to write BMP output\n";
        return 1;
    }

    std::cout << "RGA NV12 1920x1080 -> RGB888 640x640\n";

    std::cout
        << "Content: " << info.content_width << 'x' << info.content_height
        << ", pad_left=" << info.pad_left
        << ", pad_top=" << info.pad_top << '\n';

    std::cout
        << "Scale: " << info.scale_x << ", " << info.scale_y << '\n';

    std::cout << "Output: " << argv[2] << '\n';

    return 0;
}