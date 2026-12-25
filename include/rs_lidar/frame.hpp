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
 * `rings` and `point_timestamps` are populated only when
 * `ReaderConfig::include_ring_time` is enabled (zero overhead otherwise).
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
  std::vector<uint16_t> rings;
  std::vector<double> point_timestamps;

  std::size_t size() const noexcept { return points.size(); }
  bool empty() const noexcept { return points.empty(); }
  bool has_ring_time() const noexcept {
    return !rings.empty() && rings.size() == points.size() &&
           point_timestamps.size() == points.size();
  }
};

/**
 * @brief IMU sample reported by LiDARs with a built-in IMU (e.g., E1R, Airy).
 */
struct ImuData {
  bool valid = false;
  double timestamp = 0.0;  // Timestamp from rs_driver (nanoseconds)
  float orientation_x = 0.0f;
  float orientation_y = 0.0f;
  float orientation_z = 0.0f;
  float orientation_w = 1.0f;
  float angular_velocity_x = 0.0f;
  float angular_velocity_y = 0.0f;
  float angular_velocity_z = 0.0f;
  float linear_acceleration_x = 0.0f;
  float linear_acceleration_y = 0.0f;
  float linear_acceleration_z = 0.0f;
};

}  // namespace rs_lidar
