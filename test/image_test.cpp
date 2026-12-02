#include "image.hpp"

#include <gtest/gtest.h>
#include <zlib.h>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

using mcp_ros2::Picture;
using nlohmann::json;

std::uint32_t big_u32(const std::vector<std::uint8_t>& data, std::size_t at) {
    return (static_cast<std::uint32_t>(data[at]) << 24) |
           (static_cast<std::uint32_t>(data[at + 1]) << 16) |
           (static_cast<std::uint32_t>(data[at + 2]) << 8) | data[at + 3];
}

/// Decodes a PNG of the kind encode_png() writes, checking its chunk CRCs.
Picture decode_png(const std::vector<std::uint8_t>& png) {
    const std::vector<std::uint8_t> signature{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    EXPECT_TRUE(png.size() > 8 && std::equal(signature.begin(), signature.end(), png.begin()));
    Picture out;
    std::vector<std::uint8_t> compressed;
    std::size_t at = 8;
    while (at + 12 <= png.size()) {
        const std::uint32_t length = big_u32(png, at);
        const std::string type(png.begin() + static_cast<std::ptrdiff_t>(at + 4),
                               png.begin() + static_cast<std::ptrdiff_t>(at + 8));
        const std::uint8_t* data = png.data() + at + 8;
        EXPECT_EQ(big_u32(png, at + 8 + length),
                  static_cast<std::uint32_t>(::crc32(0L, png.data() + at + 4, length + 4)))
            << type;
        if (type == "IHDR") {
            out.width = big_u32(png, at + 8);
            out.height = big_u32(png, at + 12);
            EXPECT_EQ(data[8], 8);
            out.channels = data[9] == 0 ? 1 : (data[9] == 2 ? 3 : 4);
        } else if (type == "IDAT") {
            compressed.insert(compressed.end(), data, data + length);
        } else if (type == "IEND") {
            break;
        }
        at += 12 + length;
    }
    const std::size_t row = static_cast<std::size_t>(out.width) * out.channels;
    std::vector<std::uint8_t> filtered((row + 1) * out.height);
    uLongf size = static_cast<uLongf>(filtered.size());
    EXPECT_EQ(
        ::uncompress(filtered.data(), &size, compressed.data(), static_cast<uLong>(compressed.size())),
        Z_OK);
    out.pixels.resize(row * out.height);
    for (std::uint32_t y = 0; y < out.height; ++y) {
        const std::uint8_t filter = filtered[y * (row + 1)];
        const std::uint8_t* line = filtered.data() + y * (row + 1) + 1;
        std::uint8_t* recon = out.pixels.data() + y * row;
        const std::uint8_t* prior = y > 0 ? recon - row : nullptr;
        for (std::size_t i = 0; i < row; ++i) {
            const int a = i >= out.channels ? recon[i - out.channels] : 0;
            const int b = prior != nullptr ? prior[i] : 0;
            const int c = prior != nullptr && i >= out.channels ? prior[i - out.channels] : 0;
            int predicted = 0;
            if (filter == 1) {
                predicted = a;
            } else if (filter == 2) {
                predicted = b;
            } else if (filter == 3) {
                predicted = (a + b) / 2;
            } else if (filter == 4) {
                const int p = a + b - c;
                const int pa = std::abs(p - a);
                const int pb = std::abs(p - b);
                const int pc = std::abs(p - c);
                predicted = pa <= pb && pa <= pc ? a : (pb <= pc ? b : c);
            }
            recon[i] = static_cast<std::uint8_t>(line[i] + predicted);
        }
    }
    return out;
}

std::vector<std::uint8_t> pixel(const Picture& picture, std::uint32_t x, std::uint32_t y) {
    const auto* at =
        picture.pixels.data() + (static_cast<std::size_t>(y) * picture.width + x) * picture.channels;
    return {at, at + picture.channels};
}

sensor_msgs::msg::Image image(const std::string& encoding, std::uint32_t width, std::uint32_t height,
                              std::uint32_t step, std::vector<std::uint8_t> data) {
    sensor_msgs::msg::Image out;
    out.encoding = encoding;
    out.width = width;
    out.height = height;
    out.step = step;
    out.data = std::move(data);
    return out;
}

TEST(ImageTest, EncodesPngThatDecodesToTheSamePixels) {
    for (const std::uint8_t channels : {1, 3, 4}) {
        Picture picture{7, 5, channels, {}};
        for (std::uint32_t i = 0; i < 7U * 5U * channels; ++i) {
            picture.pixels.push_back(static_cast<std::uint8_t>((i * 37) ^ (i >> 3)));
        }
        const Picture decoded = decode_png(mcp_ros2::encode_png(picture));
        EXPECT_EQ(decoded.width, 7U);
        EXPECT_EQ(decoded.height, 5U);
        EXPECT_EQ(decoded.channels, channels);
        EXPECT_EQ(decoded.pixels, picture.pixels);
    }
    EXPECT_THROW(mcp_ros2::encode_png(Picture{2, 2, 3, {1, 2, 3}}), mcp_ros2::ImageError);
}

TEST(ImageTest, EncodesBase64) {
    const auto encode = [](const std::string& text) {
        return mcp_ros2::base64(std::vector<std::uint8_t>(text.begin(), text.end()));
    };
    EXPECT_EQ(encode(""), "");
    EXPECT_EQ(encode("f"), "Zg==");
    EXPECT_EQ(encode("fo"), "Zm8=");
    EXPECT_EQ(encode("foo"), "Zm9v");
    EXPECT_EQ(encode("foobar"), "Zm9vYmFy");
}

TEST(ImageTest, ShrinksByAveraging) {
    const Picture picture{4, 2, 1, {0, 0, 100, 200, 0, 0, 100, 200}};
    const Picture shrunk = mcp_ros2::shrink(picture, 2);
    EXPECT_EQ(shrunk.width, 2U);
    EXPECT_EQ(shrunk.height, 1U);
    EXPECT_EQ(shrunk.pixels, (std::vector<std::uint8_t>{0, 150}));
    EXPECT_EQ(mcp_ros2::shrink(picture, 4).pixels, picture.pixels);
}

TEST(ImageTest, ReadsCameraEncodings) {
    json details;
    // bgr8 with two bytes of row padding.
    const Picture bgr =
        mcp_ros2::camera_picture(image("bgr8", 2, 1, 8, {1, 2, 3, 4, 5, 6, 0, 0}), details);
    EXPECT_EQ(bgr.channels, 3);
    EXPECT_EQ(bgr.pixels, (std::vector<std::uint8_t>{3, 2, 1, 6, 5, 4}));

    const Picture mono = mcp_ros2::camera_picture(image("mono8", 2, 2, 2, {1, 2, 3, 4}), details);
    EXPECT_EQ(mono.channels, 1);
    EXPECT_EQ(mono.pixels, (std::vector<std::uint8_t>{1, 2, 3, 4}));

    // Big-endian 16-bit values, stretched from the darkest to the brightest.
    auto sixteen = image("mono16", 3, 1, 6, {0x00, 0x10, 0x00, 0x20, 0x00, 0x30});
    sixteen.is_bigendian = 1;
    json stretched;
    EXPECT_EQ(mcp_ros2::camera_picture(sixteen, stretched).pixels,
              (std::vector<std::uint8_t>{0, 128, 255}));
    EXPECT_EQ(stretched["values"]["darkest"], 16);
    EXPECT_EQ(stretched["values"]["brightest"], 48);

    // Depth in meters: nearer brighter, no reading black.
    std::vector<std::uint8_t> floats(12);
    const float values[3] = {1.0F, std::numeric_limits<float>::quiet_NaN(), 3.0F};
    std::memcpy(floats.data(), values, sizeof values);
    json depth;
    const Picture meters = mcp_ros2::camera_picture(image("32FC1", 3, 1, 12, floats), depth);
    EXPECT_EQ(meters.pixels, (std::vector<std::uint8_t>{255, 0, 32}));
    EXPECT_EQ(depth["depth"]["nearest"], 1.0);
    EXPECT_EQ(depth["depth"]["farthest"], 3.0);
    EXPECT_EQ(depth["depth"]["unit"], "meters");

    // UYVY gray: Y 128, U and V 128.
    const Picture yuv =
        mcp_ros2::camera_picture(image("yuv422", 2, 1, 4, {128, 128, 128, 128}), details);
    EXPECT_EQ(pixel(yuv, 0, 0), (std::vector<std::uint8_t>{130, 130, 130}));
    EXPECT_EQ(pixel(yuv, 1, 0), (std::vector<std::uint8_t>{130, 130, 130}));

    // An RGGB block becomes one pixel.
    const Picture bayer =
        mcp_ros2::camera_picture(image("bayer_rggb8", 2, 2, 2, {200, 100, 50, 10}), details);
    EXPECT_EQ(bayer.width, 1U);
    EXPECT_EQ(bayer.pixels, (std::vector<std::uint8_t>{200, 75, 10}));

    EXPECT_THROW(
        mcp_ros2::camera_picture(image("rgb16", 1, 1, 6, std::vector<std::uint8_t>(6)), details),
        mcp_ros2::ImageError);
    EXPECT_THROW(
        mcp_ros2::camera_picture(image("rgb8", 2, 2, 6, std::vector<std::uint8_t>(6)), details),
        mcp_ros2::ImageError);
}

TEST(ImageTest, PassesCompressedImagesThrough) {
    sensor_msgs::msg::CompressedImage png;
    png.format = "png";
    png.data = mcp_ros2::encode_png(Picture{3, 2, 1, std::vector<std::uint8_t>(6, 9)});
    const auto found = mcp_ros2::compressed_image(png);
    EXPECT_EQ(found.mime_type, "image/png");
    EXPECT_EQ(found.bytes, png.data);
    EXPECT_EQ(found.width, 3U);
    EXPECT_EQ(found.height, 2U);

    // A compressedDepth image: a 12-byte header, then the PNG.
    sensor_msgs::msg::CompressedImage depth;
    depth.format = "16UC1; compressedDepth png";
    depth.data = std::vector<std::uint8_t>(12, 0);
    depth.data.insert(depth.data.end(), png.data.begin(), png.data.end());
    EXPECT_EQ(mcp_ros2::compressed_image(depth).bytes, png.data);

    // A JPEG start and a baseline frame header of 20x10.
    sensor_msgs::msg::CompressedImage jpeg;
    jpeg.format = "jpeg";
    jpeg.data = {0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x04, 0x00, 0x00, 0xFF, 0xC0, 0x00, 0x11,
                 0x08, 0x00, 0x0A, 0x00, 0x14, 0x03, 0x01, 0x22, 0x00, 0xFF, 0xD9};
    const auto photo = mcp_ros2::compressed_image(jpeg);
    EXPECT_EQ(photo.mime_type, "image/jpeg");
    EXPECT_EQ(photo.width, 20U);
    EXPECT_EQ(photo.height, 10U);

    sensor_msgs::msg::CompressedImage other;
    other.format = "rvl";
    other.data = {1, 2, 3, 4};
    EXPECT_THROW(mcp_ros2::compressed_image(other), mcp_ros2::ImageError);
}

TEST(ImageTest, DrawsMapsWithYUp) {
    nav_msgs::msg::OccupancyGrid map;
    map.header.frame_id = "map";
    map.info.width = 3;
    map.info.height = 2;
    map.info.resolution = 0.5F;
    map.info.origin.position.x = -1.0;
    map.info.origin.orientation.w = 1.0;
    // Row 0 is at the origin, the bottom of the picture.
    map.data = {0, 100, -1, 50, 0, 0};
    json details;
    const Picture picture = mcp_ros2::map_picture(map, 1024, details);
    EXPECT_EQ(picture.width, 3U);
    EXPECT_EQ(picture.height, 2U);
    EXPECT_EQ(pixel(picture, 0, 1), (std::vector<std::uint8_t>{255, 255, 255}));
    EXPECT_EQ(pixel(picture, 1, 1), (std::vector<std::uint8_t>{0, 0, 0}));
    EXPECT_EQ(pixel(picture, 2, 1), (std::vector<std::uint8_t>{160, 180, 210}));
    EXPECT_EQ(pixel(picture, 0, 0), (std::vector<std::uint8_t>{128, 128, 128}));
    EXPECT_EQ(details["meters_per_pixel"], 0.5);
    EXPECT_EQ(details["origin"]["x"], -1.0);
    EXPECT_EQ(details["frame_id"], "map");

    // Scaled down, a block keeps its highest occupancy, so a wall stays black.
    nav_msgs::msg::OccupancyGrid wide;
    wide.info.width = 4;
    wide.info.height = 1;
    wide.info.resolution = 1.0F;
    wide.data = {0, 100, -1, -1};
    json scaled;
    const Picture shrunk = mcp_ros2::map_picture(wide, 2, scaled);
    EXPECT_EQ(shrunk.width, 2U);
    EXPECT_EQ(pixel(shrunk, 0, 0), (std::vector<std::uint8_t>{0, 0, 0}));
    EXPECT_EQ(pixel(shrunk, 1, 0), (std::vector<std::uint8_t>{160, 180, 210}));
    EXPECT_EQ(scaled["meters_per_pixel"], 2.0);
}

TEST(ImageTest, DrawsPointCloudsFromAbove) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "lidar";
    for (const auto& [name, offset] : {std::pair{"x", 0U}, std::pair{"y", 4U}, std::pair{"z", 8U}}) {
        sensor_msgs::msg::PointField field;
        field.name = name;
        field.offset = offset;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        cloud.fields.push_back(field);
    }
    const std::vector<std::array<float, 3>> points{
        {2.0F, 1.0F, 0.0F},
        {-1.0F, -2.0F, 1.0F},
        {std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F}};
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(points.size());
    cloud.point_step = 12;
    cloud.row_step = 12 * cloud.width;
    cloud.data.resize(cloud.row_step);
    std::memcpy(cloud.data.data(), points.data(), cloud.data.size());

    // 8 pixels across 8 meters: (x, y) lands in column 4 - y, row 4 - x.
    json details;
    const Picture picture = mcp_ros2::cloud_picture(cloud, mcp_ros2::CloudView{4, 8, {}, {}}, details);
    EXPECT_EQ(details["points"], 3);
    EXPECT_EQ(details["points_in_view"], 2);
    EXPECT_EQ(details["invalid"], 1);
    EXPECT_EQ(details["meters_per_pixel"], 1.0);
    const auto low = pixel(picture, 3, 2);
    const auto high = pixel(picture, 6, 5);
    EXPECT_NE(low, (std::vector<std::uint8_t>{0, 0, 0}));
    EXPECT_NE(low, high);
    EXPECT_GT(high[0], high[2]) << "the highest point is red";
    EXPECT_EQ(pixel(picture, 4, 4), (std::vector<std::uint8_t>{255, 255, 255})) << "the origin cross";
    EXPECT_EQ(pixel(picture, 0, 0), (std::vector<std::uint8_t>{0, 0, 0}));

    sensor_msgs::msg::PointCloud2 flat;
    EXPECT_THROW(mcp_ros2::cloud_picture(flat, {}, details), mcp_ros2::ImageError);
}

}  // namespace
