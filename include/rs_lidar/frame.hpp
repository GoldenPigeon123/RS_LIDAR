#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>
#include <vector>

namespace rs_lidar {

/**
 * @brief Compact 16-byte point matching NumPy (N, 4) float32 layout directly.
 */
struct PointXYZI {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float intensity = 0.0f;
};

static_assert(sizeof(PointXYZI) == 4 * sizeof(float),
              "PointXYZI must be tightly packed as 4 floats for zero-copy NumPy views.");
static_assert(std::is_standard_layout_v<PointXYZI> && std::is_trivially_copyable_v<PointXYZI>,
              "PointXYZI must be trivially copyable.");

/**
 * @brief A single LiDAR scan frame.
 *
 * Compatible with RoboSense rs_driver's PointCloudT concept so the driver
 * decodes packets directly into Frame without an intermediate conversion copy.
 */
struct Frame {
  using PointT = PointXYZI;
  using VectorT = std::vector<PointT>;

  uint32_t height = 0;
  uint32_t width = 0;
  bool is_dense = false;
  double timestamp = 0.0;
  uint32_t seq = 0;
  std::string frame_id;
  VectorT points;

  std::size_t size() const noexcept { return points.size(); }
  bool empty() const noexcept { return points.empty(); }
};

}  // namespace rs_lidar
