#pragma once

// Pictures for agents: camera images, occupancy grid maps and point clouds as PNG, and compressed
// camera images passed through as the JPEG or PNG they carry.

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nlohmann/json.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mcp_ros2 {

/// Thrown for a message that cannot be shown as a picture; the error message says why.
class ImageError : public std::invalid_argument {
   public:
    using std::invalid_argument::invalid_argument;
};

/// An 8-bit image without row padding: 1 channel is gray, 3 RGB and 4 RGBA.
struct Picture {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint8_t channels = 0;
    std::vector<std::uint8_t> pixels;
};

/// An image in a file format, for MCP image content.
struct EncodedImage {
    std::string mime_type;  ///< image/png or image/jpeg.
    std::vector<std::uint8_t> bytes;
    std::optional<std::uint32_t> width;  ///< When the header gives it.
    std::optional<std::uint32_t> height;
};

/// @p picture as PNG.
std::vector<std::uint8_t> encode_png(const Picture& picture);

/// @p bytes as base64.
std::string base64(const std::vector<std::uint8_t>& bytes);

/// @p picture scaled down, each pixel the average of the ones it covers, so that its longer side
/// is at most @p max_side. Returned unchanged when it already fits.
Picture shrink(const Picture& picture, std::uint32_t max_side);

/// A camera image as a picture. Depth images (16UC1 in millimeters, 32FC1 in meters) become gray
/// with nearer brighter and no reading black; @p details gets their value range. Throws ImageError
/// for an encoding it cannot show.
Picture camera_picture(const sensor_msgs::msg::Image& image, nlohmann::json& details);

/// The JPEG or PNG image a CompressedImage carries, found by its leading bytes; a compressedDepth
/// image's PNG follows a 12-byte header. Throws ImageError for anything else.
EncodedImage compressed_image(const sensor_msgs::msg::CompressedImage& image);

/// An occupancy grid as a picture with +y up: free white, occupied black, gray in between and
/// unknown light blue. A grid larger than @p max_side is scaled down keeping each block's highest
/// occupancy, so thin walls stay visible. @p details gets the scale and the origin.
Picture map_picture(const nav_msgs::msg::OccupancyGrid& map, std::uint32_t max_side,
                    nlohmann::json& details);

/// How to draw a point cloud from above.
struct CloudView {
    double range = 10;            ///< Meters shown in each direction from the frame origin.
    std::uint32_t size = 512;     ///< Side of the square picture, in pixels.
    std::optional<double> z_min;  ///< Points lower than this are left out.
    std::optional<double> z_max;  ///< Points higher than this are left out.
};

/// A point cloud seen from above, in its own frame: +x up, +y left, the frame origin in the
/// middle (marked with a white cross), each pixel colored by its highest point, blue lowest to red
/// highest. @p details gets the counts, the height range and the scale. Throws ImageError when the
/// cloud has no float x, y and z fields.
Picture cloud_picture(const sensor_msgs::msg::PointCloud2& cloud, const CloudView& view,
                      nlohmann::json& details);

}  // namespace mcp_ros2
