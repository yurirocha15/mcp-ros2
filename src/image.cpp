#include "image.hpp"

#include <zlib.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>

namespace mcp_ros2 {

using nlohmann::json;

namespace {

// PNG.

void put_u32(std::vector<std::uint8_t>& out, std::uint32_t value) {
    out.push_back(static_cast<std::uint8_t>(value >> 24));
    out.push_back(static_cast<std::uint8_t>(value >> 16));
    out.push_back(static_cast<std::uint8_t>(value >> 8));
    out.push_back(static_cast<std::uint8_t>(value));
}

void put_chunk(std::vector<std::uint8_t>& out, const char* type,
               const std::vector<std::uint8_t>& data) {
    put_u32(out, static_cast<std::uint32_t>(data.size()));
    const std::size_t start = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), data.begin(), data.end());
    const auto crc = ::crc32(0L, out.data() + start, static_cast<uInt>(data.size() + 4));
    put_u32(out, static_cast<std::uint32_t>(crc));
}

int paeth(int a, int b, int c) {
    const int p = a + b - c;
    const int pa = std::abs(p - a);
    const int pb = std::abs(p - b);
    const int pc = std::abs(p - c);
    if (pa <= pb && pa <= pc) {
        return a;
    }
    return pb <= pc ? b : c;
}

/// Appends @p row filtered with the PNG filter that leaves the smallest sum of absolute values,
/// the usual heuristic for good compression.
void put_filtered_row(std::vector<std::uint8_t>& out, const std::uint8_t* row,
                      const std::uint8_t* prior, std::size_t size, std::size_t bpp) {
    std::array<std::vector<std::uint8_t>, 5> candidates;
    std::array<std::uint64_t, 5> costs{};
    for (int filter = 0; filter < 5; ++filter) {
        auto& line = candidates[static_cast<std::size_t>(filter)];
        line.resize(size);
        std::uint64_t cost = 0;
        for (std::size_t i = 0; i < size; ++i) {
            const int a = i >= bpp ? row[i - bpp] : 0;
            const int b = prior != nullptr ? prior[i] : 0;
            const int c = prior != nullptr && i >= bpp ? prior[i - bpp] : 0;
            int predicted = 0;
            switch (filter) {
                case 1:
                    predicted = a;
                    break;
                case 2:
                    predicted = b;
                    break;
                case 3:
                    predicted = (a + b) / 2;
                    break;
                case 4:
                    predicted = paeth(a, b, c);
                    break;
                default:
                    break;
            }
            const auto value = static_cast<std::uint8_t>(row[i] - predicted);
            line[i] = value;
            cost +=
                static_cast<std::uint64_t>(std::abs(static_cast<int>(static_cast<std::int8_t>(value))));
        }
        costs[static_cast<std::size_t>(filter)] = cost;
    }
    const auto best =
        static_cast<std::size_t>(std::min_element(costs.begin(), costs.end()) - costs.begin());
    out.push_back(static_cast<std::uint8_t>(best));
    out.insert(out.end(), candidates[best].begin(), candidates[best].end());
}

// Reading values of any byte order.

template <typename T>
T read_value(const std::uint8_t* at, bool big_endian) {
    std::array<std::uint8_t, sizeof(T)> bytes{};
    std::memcpy(bytes.data(), at, sizeof(T));
    if (big_endian != (std::endian::native == std::endian::big)) {
        std::reverse(bytes.begin(), bytes.end());
    }
    T value{};
    std::memcpy(&value, bytes.data(), sizeof(T));
    return value;
}

std::uint8_t clamp_byte(double value) {
    return static_cast<std::uint8_t>(std::clamp(std::lround(value), 0L, 255L));
}

/// BT.601 YUV to RGB.
void yuv_to_rgb(int y, int u, int v, std::uint8_t* out) {
    const double c = y - 16;
    const double d = u - 128;
    const double e = v - 128;
    out[0] = clamp_byte(1.164 * c + 1.596 * e);
    out[1] = clamp_byte(1.164 * c - 0.392 * d - 0.813 * e);
    out[2] = clamp_byte(1.164 * c + 2.017 * d);
}

const char* const g_ENCODINGS =
    "rgb8, bgr8, rgba8, bgra8, mono8, 8UC1, mono16, 16UC1, 32FC1, yuv422 (uyvy), yuv422_yuy2 "
    "(yuyv) and the 8-bit Bayer encodings";

/// Bytes per pixel of the encodings camera_picture() reads, or 0.
std::size_t bytes_per_pixel(const std::string& encoding) {
    if (encoding == "rgb8" || encoding == "bgr8") {
        return 3;
    }
    if (encoding == "rgba8" || encoding == "bgra8" || encoding == "32FC1") {
        return 4;
    }
    if (encoding == "mono8" || encoding == "8UC1" || encoding.starts_with("bayer_")) {
        return encoding.starts_with("bayer_") && !encoding.ends_with("8") ? 0 : 1;
    }
    if (encoding == "mono16" || encoding == "16UC1" || encoding == "yuv422" || encoding == "uyvy" ||
        encoding == "yuv422_yuy2" || encoding == "yuyv") {
        return 2;
    }
    return 0;
}

/// Depth values as gray: nearer brighter (255 down to 32), no reading (zero, NaN or infinite) black.
Picture depth_picture(std::uint32_t width, std::uint32_t height, const std::vector<double>& depth,
                      const char* unit, json& details) {
    double low = std::numeric_limits<double>::infinity();
    double high = -std::numeric_limits<double>::infinity();
    for (const double value : depth) {
        if (std::isfinite(value) && value > 0) {
            low = std::min(low, value);
            high = std::max(high, value);
        }
    }
    Picture out{width, height, 1, std::vector<std::uint8_t>(depth.size(), 0)};
    if (low > high) {
        details["note"] = "The image has no depth readings.";
        return out;
    }
    const double span = high > low ? high - low : 1;
    for (std::size_t i = 0; i < depth.size(); ++i) {
        const double value = depth[i];
        if (std::isfinite(value) && value > 0) {
            out.pixels[i] = clamp_byte(255.0 - (value - low) / span * 223.0);
        }
    }
    details["depth"] = {{"nearest", low}, {"farthest", high}, {"unit", unit}};
    details["legend"] = "Nearer is brighter; black has no reading.";
    return out;
}

/// The red, green and blue of a Bayer pattern such as rggb: the positions of each in a 2x2 block.
std::array<int, 4> bayer_layout(const std::string& encoding) {
    // Indices into a 2x2 block (top-left, top-right, bottom-left, bottom-right): R, G1, G2, B.
    if (encoding.starts_with("bayer_rggb")) {
        return {0, 1, 2, 3};
    }
    if (encoding.starts_with("bayer_bggr")) {
        return {3, 1, 2, 0};
    }
    if (encoding.starts_with("bayer_gbrg")) {
        return {2, 0, 3, 1};
    }
    if (encoding.starts_with("bayer_grbg")) {
        return {1, 0, 3, 2};
    }
    throw ImageError("Unknown Bayer pattern " + encoding);
}

std::optional<std::pair<std::uint32_t, std::uint32_t>> jpeg_size(const std::vector<std::uint8_t>& data,
                                                                 std::size_t start) {
    std::size_t i = start + 2;
    while (i + 9 < data.size()) {
        if (data[i] != 0xFF) {
            return std::nullopt;
        }
        const std::uint8_t marker = data[i + 1];
        if (marker == 0xFF) {
            ++i;
            continue;
        }
        const bool frame =
            marker >= 0xC0 && marker <= 0xCF && marker != 0xC4 && marker != 0xC8 && marker != 0xCC;
        if (frame) {
            const std::uint32_t height = (static_cast<std::uint32_t>(data[i + 5]) << 8) | data[i + 6];
            const std::uint32_t width = (static_cast<std::uint32_t>(data[i + 7]) << 8) | data[i + 8];
            return std::pair{width, height};
        }
        const std::size_t length = (static_cast<std::size_t>(data[i + 2]) << 8) | data[i + 3];
        i += 2 + length;
    }
    return std::nullopt;
}

/// Turbo color map, blue (0) to red (1), as a polynomial fit.
std::array<std::uint8_t, 3> turbo(double t) {
    t = std::clamp(t, 0.0, 1.0);
    const double r =
        0.13572138 +
        t * (4.61539260 +
             t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))));
    const double g =
        0.09140261 +
        t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))));
    const double b =
        0.10667330 +
        t * (12.64194608 +
             t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))));
    return {clamp_byte(r * 255), clamp_byte(g * 255), clamp_byte(b * 255)};
}

double yaw_degrees(const geometry_msgs::msg::Quaternion& q) {
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    return std::round(yaw * 180.0 / std::numbers::pi * 1000.0) / 1000.0;
}

}  // namespace

std::vector<std::uint8_t> encode_png(const Picture& picture) {
    std::uint8_t color_type = 0;
    switch (picture.channels) {
        case 1:
            color_type = 0;
            break;
        case 3:
            color_type = 2;
            break;
        case 4:
            color_type = 6;
            break;
        default:
            throw ImageError("a picture has 1, 3 or 4 channels");
    }
    const std::size_t row_size = static_cast<std::size_t>(picture.width) * picture.channels;
    if (picture.width == 0 || picture.height == 0 ||
        picture.pixels.size() != row_size * picture.height) {
        throw ImageError("the picture's pixels do not match its size");
    }

    std::vector<std::uint8_t> filtered;
    filtered.reserve((row_size + 1) * picture.height);
    for (std::uint32_t y = 0; y < picture.height; ++y) {
        const std::uint8_t* row = picture.pixels.data() + y * row_size;
        put_filtered_row(filtered, row, y > 0 ? row - row_size : nullptr, row_size, picture.channels);
    }
    uLongf compressed_size = ::compressBound(static_cast<uLong>(filtered.size()));
    std::vector<std::uint8_t> compressed(compressed_size);
    if (::compress2(compressed.data(), &compressed_size, filtered.data(),
                    static_cast<uLong>(filtered.size()), 6) != Z_OK) {
        throw ImageError("cannot compress the image");
    }
    compressed.resize(compressed_size);

    std::vector<std::uint8_t> out{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    std::vector<std::uint8_t> header;
    put_u32(header, picture.width);
    put_u32(header, picture.height);
    header.insert(header.end(), {8, color_type, 0, 0, 0});
    put_chunk(out, "IHDR", header);
    put_chunk(out, "IDAT", compressed);
    put_chunk(out, "IEND", {});
    return out;
}

std::string base64(const std::vector<std::uint8_t>& bytes) {
    static constexpr char g_ALPHABET[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((bytes.size() + 2) / 3 * 4);
    std::size_t i = 0;
    for (; i + 2 < bytes.size(); i += 3) {
        const std::uint32_t triple = (static_cast<std::uint32_t>(bytes[i]) << 16) |
                                     (static_cast<std::uint32_t>(bytes[i + 1]) << 8) | bytes[i + 2];
        out += g_ALPHABET[(triple >> 18) & 0x3F];
        out += g_ALPHABET[(triple >> 12) & 0x3F];
        out += g_ALPHABET[(triple >> 6) & 0x3F];
        out += g_ALPHABET[triple & 0x3F];
    }
    if (const std::size_t left = bytes.size() - i; left > 0) {
        std::uint32_t triple = static_cast<std::uint32_t>(bytes[i]) << 16;
        if (left == 2) {
            triple |= static_cast<std::uint32_t>(bytes[i + 1]) << 8;
        }
        out += g_ALPHABET[(triple >> 18) & 0x3F];
        out += g_ALPHABET[(triple >> 12) & 0x3F];
        out += left == 2 ? g_ALPHABET[(triple >> 6) & 0x3F] : '=';
        out += '=';
    }
    return out;
}

Picture shrink(const Picture& picture, std::uint32_t max_side) {
    const std::uint32_t longer = std::max(picture.width, picture.height);
    if (max_side == 0 || longer <= max_side) {
        return picture;
    }
    const double scale = static_cast<double>(max_side) / longer;
    const auto width =
        std::max<std::uint32_t>(1, static_cast<std::uint32_t>(std::lround(picture.width * scale)));
    const auto height =
        std::max<std::uint32_t>(1, static_cast<std::uint32_t>(std::lround(picture.height * scale)));
    const std::size_t channels = picture.channels;
    Picture out{width, height, picture.channels,
                std::vector<std::uint8_t>(static_cast<std::size_t>(width) * height * channels)};
    for (std::uint32_t oy = 0; oy < height; ++oy) {
        const std::uint64_t y0 = static_cast<std::uint64_t>(oy) * picture.height / height;
        const std::uint64_t y1 = std::max<std::uint64_t>(
            y0 + 1, static_cast<std::uint64_t>(oy + 1) * picture.height / height);
        for (std::uint32_t ox = 0; ox < width; ++ox) {
            const std::uint64_t x0 = static_cast<std::uint64_t>(ox) * picture.width / width;
            const std::uint64_t x1 = std::max<std::uint64_t>(
                x0 + 1, static_cast<std::uint64_t>(ox + 1) * picture.width / width);
            std::array<std::uint64_t, 4> sums{};
            for (std::uint64_t y = y0; y < y1; ++y) {
                const std::uint8_t* row = picture.pixels.data() + y * picture.width * channels;
                for (std::uint64_t x = x0; x < x1; ++x) {
                    for (std::size_t c = 0; c < channels; ++c) {
                        sums[c] += row[x * channels + c];
                    }
                }
            }
            const std::uint64_t count = (y1 - y0) * (x1 - x0);
            std::uint8_t* pixel =
                out.pixels.data() + (static_cast<std::size_t>(oy) * width + ox) * channels;
            for (std::size_t c = 0; c < channels; ++c) {
                pixel[c] = static_cast<std::uint8_t>((sums[c] + count / 2) / count);
            }
        }
    }
    return out;
}

Picture camera_picture(const sensor_msgs::msg::Image& image, json& details) {
    const std::string& encoding = image.encoding;
    const std::size_t bpp = bytes_per_pixel(encoding);
    if (bpp == 0) {
        throw ImageError("Cannot show the image encoding '" + encoding + "'; view_image reads " +
                         g_ENCODINGS + ".");
    }
    const std::uint32_t width = image.width;
    const std::uint32_t height = image.height;
    if (width == 0 || height == 0) {
        throw ImageError("The image is empty (" + std::to_string(width) + "x" + std::to_string(height) +
                         ").");
    }
    if (static_cast<std::uint64_t>(image.step) < static_cast<std::uint64_t>(width) * bpp ||
        image.data.size() < static_cast<std::uint64_t>(image.step) * height) {
        throw ImageError("The image's data is shorter than its width, height and step say.");
    }
    if ((encoding.starts_with("yuv422") || encoding == "uyvy" || encoding == "yuyv") &&
        width % 2 != 0) {
        throw ImageError("A " + encoding + " image has an even width.");
    }
    const bool big_endian = image.is_bigendian != 0;
    const std::size_t pixels = static_cast<std::size_t>(width) * height;
    const auto row = [&image](std::uint32_t y) {
        return image.data.data() + static_cast<std::size_t>(y) * image.step;
    };

    if (encoding == "rgb8" || encoding == "bgr8" || encoding == "rgba8" || encoding == "bgra8") {
        const bool swap = encoding.starts_with("bgr");
        Picture out{width, height, static_cast<std::uint8_t>(bpp),
                    std::vector<std::uint8_t>(pixels * bpp)};
        for (std::uint32_t y = 0; y < height; ++y) {
            std::memcpy(out.pixels.data() + static_cast<std::size_t>(y) * width * bpp, row(y),
                        width * bpp);
            if (swap) {
                for (std::uint32_t x = 0; x < width; ++x) {
                    std::uint8_t* pixel =
                        out.pixels.data() + (static_cast<std::size_t>(y) * width + x) * bpp;
                    std::swap(pixel[0], pixel[2]);
                }
            }
        }
        return out;
    }
    if (encoding == "mono8" || encoding == "8UC1") {
        Picture out{width, height, 1, std::vector<std::uint8_t>(pixels)};
        for (std::uint32_t y = 0; y < height; ++y) {
            std::memcpy(out.pixels.data() + static_cast<std::size_t>(y) * width, row(y), width);
        }
        return out;
    }
    if (encoding.starts_with("bayer_")) {
        // Each 2x2 block becomes one pixel: half the width and height, no interpolation.
        if (width < 2 || height < 2) {
            throw ImageError("A Bayer image is at least 2x2.");
        }
        const auto layout = bayer_layout(encoding);
        const std::uint32_t out_width = width / 2;
        const std::uint32_t out_height = height / 2;
        Picture out{out_width, out_height, 3,
                    std::vector<std::uint8_t>(static_cast<std::size_t>(out_width) * out_height * 3)};
        for (std::uint32_t y = 0; y < out_height; ++y) {
            for (std::uint32_t x = 0; x < out_width; ++x) {
                const std::array<std::uint8_t, 4> block{row(2 * y)[2 * x], row(2 * y)[2 * x + 1],
                                                        row(2 * y + 1)[2 * x],
                                                        row(2 * y + 1)[2 * x + 1]};
                std::uint8_t* pixel =
                    out.pixels.data() + (static_cast<std::size_t>(y) * out_width + x) * 3;
                pixel[0] = block[static_cast<std::size_t>(layout[0])];
                pixel[1] = static_cast<std::uint8_t>((block[static_cast<std::size_t>(layout[1])] +
                                                      block[static_cast<std::size_t>(layout[2])]) /
                                                     2);
                pixel[2] = block[static_cast<std::size_t>(layout[3])];
            }
        }
        details["note"] = "Bayer image shown at half size, one pixel per 2x2 block.";
        return out;
    }
    if (encoding == "yuv422" || encoding == "uyvy" || encoding == "yuv422_yuy2" || encoding == "yuyv") {
        // UYVY: U Y0 V Y1; YUYV: Y0 U Y1 V. Each four bytes are two pixels.
        const bool uyvy = encoding == "yuv422" || encoding == "uyvy";
        Picture out{width, height, 3, std::vector<std::uint8_t>(pixels * 3)};
        for (std::uint32_t y = 0; y < height; ++y) {
            const std::uint8_t* in = row(y);
            for (std::uint32_t x = 0; x < width; x += 2) {
                const std::uint8_t* quad = in + static_cast<std::size_t>(x) * 2;
                const int y0 = uyvy ? quad[1] : quad[0];
                const int y1 = uyvy ? quad[3] : quad[2];
                const int u = uyvy ? quad[0] : quad[1];
                const int v = uyvy ? quad[2] : quad[3];
                std::uint8_t* pixel = out.pixels.data() + (static_cast<std::size_t>(y) * width + x) * 3;
                yuv_to_rgb(y0, u, v, pixel);
                yuv_to_rgb(y1, u, v, pixel + 3);
            }
        }
        return out;
    }
    if (encoding == "mono16") {
        // Stretched from the darkest to the brightest value, since many cameras use 10 or 12 bits.
        std::vector<std::uint16_t> values(pixels);
        for (std::uint32_t y = 0; y < height; ++y) {
            for (std::uint32_t x = 0; x < width; ++x) {
                values[static_cast<std::size_t>(y) * width + x] =
                    read_value<std::uint16_t>(row(y) + static_cast<std::size_t>(x) * 2, big_endian);
            }
        }
        const auto [low, high] = std::minmax_element(values.begin(), values.end());
        const double span = *high > *low ? *high - *low : 1;
        Picture out{width, height, 1, std::vector<std::uint8_t>(pixels)};
        for (std::size_t i = 0; i < pixels; ++i) {
            out.pixels[i] = clamp_byte((values[i] - *low) / span * 255.0);
        }
        details["values"] = {{"darkest", *low}, {"brightest", *high}};
        details["legend"] = "Values stretched from darkest (black) to brightest (white).";
        return out;
    }
    std::vector<double> depth(pixels);
    const bool millimeters = encoding == "16UC1";
    for (std::uint32_t y = 0; y < height; ++y) {
        for (std::uint32_t x = 0; x < width; ++x) {
            const std::uint8_t* at = row(y) + static_cast<std::size_t>(x) * bpp;
            depth[static_cast<std::size_t>(y) * width + x] =
                millimeters ? static_cast<double>(read_value<std::uint16_t>(at, big_endian))
                            : static_cast<double>(read_value<float>(at, big_endian));
        }
    }
    return depth_picture(width, height, depth, millimeters ? "millimeters" : "meters", details);
}

EncodedImage compressed_image(const sensor_msgs::msg::CompressedImage& image) {
    const auto& data = image.data;
    const auto is_png = [&data](std::size_t at) {
        static constexpr std::array<std::uint8_t, 8> g_SIGNATURE{0x89, 'P',  'N',  'G',
                                                                 '\r', '\n', 0x1A, '\n'};
        return data.size() >= at + 24 && std::equal(g_SIGNATURE.begin(), g_SIGNATURE.end(),
                                                    data.begin() + static_cast<std::ptrdiff_t>(at));
    };
    const auto is_jpeg = [&data](std::size_t at) {
        return data.size() >= at + 3 && data[at] == 0xFF && data[at + 1] == 0xD8 &&
               data[at + 2] == 0xFF;
    };
    // A compressedDepth image starts with a 12-byte configuration header.
    for (const std::size_t at : {std::size_t{0}, std::size_t{12}}) {
        if (is_png(at)) {
            const auto big = [&data, at](std::size_t offset) {
                return (static_cast<std::uint32_t>(data[at + offset]) << 24) |
                       (static_cast<std::uint32_t>(data[at + offset + 1]) << 16) |
                       (static_cast<std::uint32_t>(data[at + offset + 2]) << 8) | data[at + offset + 3];
            };
            return EncodedImage{"image/png",
                                {data.begin() + static_cast<std::ptrdiff_t>(at), data.end()},
                                big(16),
                                big(20)};
        }
        if (is_jpeg(at)) {
            EncodedImage out{"image/jpeg",
                             {data.begin() + static_cast<std::ptrdiff_t>(at), data.end()},
                             std::nullopt,
                             std::nullopt};
            if (const auto size = jpeg_size(data, at)) {
                out.width = size->first;
                out.height = size->second;
            }
            return out;
        }
    }
    throw ImageError("The compressed image (format '" + image.format +
                     "') is neither JPEG nor PNG, so it cannot be shown.");
}

Picture map_picture(const nav_msgs::msg::OccupancyGrid& map, std::uint32_t max_side, json& details) {
    const std::uint32_t width = map.info.width;
    const std::uint32_t height = map.info.height;
    if (width == 0 || height == 0) {
        throw ImageError("The map is empty.");
    }
    if (map.data.size() < static_cast<std::size_t>(width) * height) {
        throw ImageError("The map has fewer cells than its width and height say.");
    }
    const std::uint32_t longer = std::max(width, height);
    const std::uint32_t factor =
        max_side == 0 || longer <= max_side ? 1 : (longer + max_side - 1) / max_side;
    const std::uint32_t out_width = (width + factor - 1) / factor;
    const std::uint32_t out_height = (height + factor - 1) / factor;
    Picture out{out_width, out_height, 3,
                std::vector<std::uint8_t>(static_cast<std::size_t>(out_width) * out_height * 3)};
    for (std::uint32_t oy = 0; oy < out_height; ++oy) {
        for (std::uint32_t ox = 0; ox < out_width; ++ox) {
            int value = -1;
            for (std::uint32_t y = oy * factor; y < std::min(height, (oy + 1) * factor); ++y) {
                for (std::uint32_t x = ox * factor; x < std::min(width, (ox + 1) * factor); ++x) {
                    const int cell = map.data[static_cast<std::size_t>(y) * width + x];
                    if (cell >= 0) {
                        value = std::max(value, std::min(cell, 100));
                    }
                }
            }
            // Row 0 of the grid is at the origin, the bottom of the picture.
            std::uint8_t* pixel = out.pixels.data() +
                                  (static_cast<std::size_t>(out_height - 1 - oy) * out_width + ox) * 3;
            if (value < 0) {
                pixel[0] = 160;
                pixel[1] = 180;
                pixel[2] = 210;
            } else {
                const std::uint8_t gray = clamp_byte(255.0 - value * 2.55);
                pixel[0] = pixel[1] = pixel[2] = gray;
            }
        }
    }
    const auto& origin = map.info.origin;
    details["frame_id"] = map.header.frame_id;
    details["cells"] = {{"width", width}, {"height", height}, {"resolution", map.info.resolution}};
    details["origin"] = {{"x", origin.position.x},
                         {"y", origin.position.y},
                         {"yaw_degrees", yaw_degrees(origin.orientation)}};
    details["meters_per_pixel"] = map.info.resolution * factor;
    details["legend"] =
        "White is free, black occupied, gray in between, light blue unknown. Up is +y and right is +x "
        "of the grid; its bottom-left corner is at origin, turned by origin.yaw_degrees.";
    return out;
}

Picture cloud_picture(const sensor_msgs::msg::PointCloud2& cloud, const CloudView& view,
                      json& details) {
    struct Field {
        std::uint32_t offset = 0;
        std::uint8_t datatype = 0;
    };
    std::optional<Field> fx;
    std::optional<Field> fy;
    std::optional<Field> fz;
    for (const auto& field : cloud.fields) {
        const Field found{field.offset, field.datatype};
        if (field.name == "x") {
            fx = found;
        } else if (field.name == "y") {
            fy = found;
        } else if (field.name == "z") {
            fz = found;
        }
    }
    using Point = sensor_msgs::msg::PointField;
    const auto usable = [](const std::optional<Field>& field) {
        return field && (field->datatype == Point::FLOAT32 || field->datatype == Point::FLOAT64);
    };
    if (!usable(fx) || !usable(fy) || !usable(fz)) {
        throw ImageError("The point cloud has no float32 or float64 x, y and z fields.");
    }
    const bool big_endian = cloud.is_bigendian;
    const auto read = [&cloud, big_endian](const Field& field,
                                           std::size_t base) -> std::optional<double> {
        const std::size_t size = field.datatype == Point::FLOAT32 ? 4 : 8;
        if (base + field.offset + size > cloud.data.size()) {
            return std::nullopt;
        }
        const std::uint8_t* at = cloud.data.data() + base + field.offset;
        return field.datatype == Point::FLOAT32 ? static_cast<double>(read_value<float>(at, big_endian))
                                                : read_value<double>(at, big_endian);
    };

    const std::uint32_t size = view.size;
    const double scale = size / (2 * view.range);
    std::vector<double> top(static_cast<std::size_t>(size) * size,
                            -std::numeric_limits<double>::infinity());
    std::size_t total = 0;
    std::size_t shown = 0;
    std::size_t invalid = 0;
    double z_low = std::numeric_limits<double>::infinity();
    double z_high = -std::numeric_limits<double>::infinity();
    for (std::uint32_t r = 0; r < cloud.height; ++r) {
        for (std::uint32_t c = 0; c < cloud.width; ++c) {
            ++total;
            const std::size_t base = static_cast<std::size_t>(r) * cloud.row_step +
                                     static_cast<std::size_t>(c) * cloud.point_step;
            const auto x = read(*fx, base);
            const auto y = read(*fy, base);
            const auto z = read(*fz, base);
            if (!x || !y || !z || !std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
                ++invalid;
                continue;
            }
            if ((view.z_min && *z < *view.z_min) || (view.z_max && *z > *view.z_max)) {
                continue;
            }
            const double column = std::floor((view.range - *y) * scale);
            const double line = std::floor((view.range - *x) * scale);
            if (column < 0 || line < 0 || column >= size || line >= size) {
                continue;
            }
            ++shown;
            double& cell =
                top[static_cast<std::size_t>(line) * size + static_cast<std::size_t>(column)];
            cell = std::max(cell, *z);
            z_low = std::min(z_low, *z);
            z_high = std::max(z_high, *z);
        }
    }

    const double low = view.z_min.value_or(z_low);
    const double high = view.z_max.value_or(z_high);
    const double span = high > low ? high - low : 1;
    Picture out{size, size, 3, std::vector<std::uint8_t>(static_cast<std::size_t>(size) * size * 3, 0)};
    for (std::size_t i = 0; i < top.size(); ++i) {
        if (std::isfinite(top[i])) {
            const auto color = turbo((top[i] - low) / span);
            std::copy(color.begin(), color.end(),
                      out.pixels.begin() + static_cast<std::ptrdiff_t>(i * 3));
        }
    }
    // A white cross at the frame origin.
    const auto center = static_cast<std::int64_t>(size / 2);
    for (std::int64_t d = -4; d <= 4; ++d) {
        for (const auto& [px, py] : {std::pair{center + d, center}, std::pair{center, center + d}}) {
            if (px >= 0 && py >= 0 && px < size && py < size) {
                std::fill_n(out.pixels.begin() + static_cast<std::ptrdiff_t>((py * size + px) * 3), 3,
                            255);
            }
        }
    }

    details["frame_id"] = cloud.header.frame_id;
    details["points"] = total;
    details["points_in_view"] = shown;
    if (invalid > 0) {
        details["invalid"] = invalid;
    }
    if (shown > 0) {
        details["heights"] = {{"lowest", z_low}, {"highest", z_high}};
    }
    details["meters_per_pixel"] = 2 * view.range / size;
    details["legend"] =
        "Seen from above in the cloud's frame: up is +x, left is +y, the white cross is the frame "
        "origin, and each pixel's color is its highest point, blue lowest to red highest.";
    return out;
}

}  // namespace mcp_ros2
