#include "drive/camera.hpp"

#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>
#include <png.h>
#include <stdexcept>

namespace drive
{
namespace
{
void checkDimensions(unsigned width, unsigned height)
{
    // Newer Navtech scans contain 6,859 columns while keeping the decoded raster small.
    if (!width || !height || width>8192 || height>5000 || uint64_t(width)*height>30000000)
        throw std::runtime_error("image dimensions out of range");
}

struct PngReader
{
    png_image info{};
    PngReader() { info.version = PNG_IMAGE_VERSION; }
    ~PngReader() { png_image_free(&info); }
};

Image png(const Header& h, bool rgb)
{
    PngReader reader;
    auto& result = reader.info;
    if (!png_image_begin_read_from_memory(&result, bytes(h), h.bytes))
        throw std::runtime_error("invalid PNG frame");
    checkDimensions(result.width, result.height);
    result.format = rgb ? PNG_FORMAT_RGB : PNG_FORMAT_GRAY;
    Image output{result.width, result.height, std::vector<unsigned char>(PNG_IMAGE_SIZE(result))};
    if (!png_image_finish_read(&result, nullptr, output.pixels.data(), 0, nullptr))
        throw std::runtime_error("PNG decode failed");
    return output;
}

struct JpegFailure
{
    jpeg_error_mgr errors{};
    std::jmp_buf jump{};
};
void jpegError(j_common_ptr reader)
{
    auto* error = reinterpret_cast<JpegFailure*>(reader->err);
    std::longjmp(error->jump, 1);
}

struct JpegReader
{
    jpeg_decompress_struct decoder{};
    ~JpegReader() { jpeg_destroy_decompress(&decoder); }
};

Image jpeg(const Header& h, bool rgb)
{
    // Keep C++ ownership outside the libjpeg jump target's protected operations.
    auto errors = std::make_unique<JpegFailure>();
    auto reader = std::make_unique<JpegReader>();
    auto& decoder = reader->decoder;
    auto output = std::make_unique<Image>();
    decoder.err = jpeg_std_error(&errors->errors);
    errors->errors.error_exit = jpegError;
    if (setjmp(errors->jump))
        throw std::runtime_error("JPEG decode failed");
    jpeg_create_decompress(&decoder);
    jpeg_mem_src(&decoder, bytes(h), h.bytes);
    if (jpeg_read_header(&decoder, TRUE) != JPEG_HEADER_OK)
        throw std::runtime_error("invalid JPEG frame");
    checkDimensions(decoder.image_width, decoder.image_height);
    decoder.out_color_space = rgb ? JCS_RGB : JCS_GRAYSCALE;
    jpeg_start_decompress(&decoder);
    output->width = decoder.output_width;
    output->height = decoder.output_height;
    const auto stride = static_cast<size_t>(output->width)*decoder.output_components;
    output->pixels.resize(stride*output->height);
    while (decoder.output_scanline < decoder.output_height)
    {
        auto* row = output->pixels.data() + decoder.output_scanline*stride;
        if (jpeg_read_scanlines(&decoder, &row, 1) != 1)
            throw std::runtime_error("truncated JPEG scan");
    }
    jpeg_finish_decompress(&decoder);
    return std::move(*output);
}
} // namespace

Image decodeCamera(const Header& h, bool rgb)
{
    const auto* data = bytes(h);
    if (h.bytes >= 2 && data[0] == 0xff && data[1] == 0xd8)
        return jpeg(h,rgb);
    return png(h,rgb);
}
} // namespace drive
