#pragma once

#include "rs_lidar/frame.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace rs_lidar {

/**
 * @brief Configuration for LidarReader.
 *
 * Leave pcap_path empty for live online LiDAR streaming; set pcap_path to
 * replay a recorded PCAP file.
 */
struct ReaderConfig {
  std::string lidar_type = "RSE1";
  std::string pcap_path;
  uint16_t msop_port = 6699;
  uint16_t difop_port = 7788;
  uint16_t imu_port = 0;               // 0 disables IMU; >0 enables IMU stream
  std::string host_address = "0.0.0.0";   // Local NIC address (multi-LiDAR)
  std::string group_address = "0.0.0.0";  // Multicast group address
  bool use_vlan = false;
  bool use_lidar_clock = false;
  uint32_t socket_recv_buf = 106496;   // Bytes (increase for high-rate multi-LiDAR)
  std::string frame_id = "rslidar";
  float pcap_rate = 1.0f;
  bool pcap_repeat = false;
  float min_distance = 0.0f;           // <= 0 disables lower bound
  float max_distance = 0.0f;           // <= 0 disables upper bound
  bool drop_invalid = true;            // Drop NaN / Inf points
  bool include_ring_time = false;      // Also fill Frame::rings & Frame::point_timestamps
  std::size_t max_queue_size = 16;     // Bounded frame queue; oldest dropped when full
  std::size_t max_imu_queue_size = 256;  // Bounded IMU queue; oldest dropped when full
};

struct DeviceInfo {
  bool valid = false;
  std::string sn;
  std::string mac;
  std::string top_version;
  std::string bottom_version;
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float qx = 0.0f;
  float qy = 0.0f;
  float qz = 0.0f;
  float qw = 1.0f;
};

struct DeviceStatus {
  bool valid = false;
  float voltage = 0.0f;
};

/**
 * @brief Lightweight, PCL-free RoboSense LiDAR reader.
 *
 * Hides rs_driver behind PIMPL so downstream C++ and Python code compiles
 * quickly and never depends on rs_driver headers or PCL.
 */
class LidarReader {
public:
  explicit LidarReader(ReaderConfig config = {});
  ~LidarReader();

  LidarReader(const LidarReader&) = delete;
  LidarReader& operator=(const LidarReader&) = delete;
  LidarReader(LidarReader&&) noexcept;
  LidarReader& operator=(LidarReader&&) noexcept;

  /**
   * @brief Initialize and start receiving/parsing packets.
   * @throws std::invalid_argument on invalid configuration.
   * @throws std::runtime_error if the driver fails to initialize or start.
   */
  void start();

  /**
   * @brief Stop receiving packets (idempotent and safe to call repeatedly).
   */
  void stop() noexcept;

  bool is_running() const noexcept;
  bool has_error() const noexcept;
  std::string last_error() const;

  /**
   * @brief Wait up to timeout_ms milliseconds for the next point cloud frame.
   * @return Frame on success, std::nullopt on timeout or after stop/EOF.
   */
  std::optional<Frame> read(uint32_t timeout_ms = 1000);

  /**
   * @brief Wait up to timeout_ms milliseconds for the next IMU sample.
   * @return ImuData on success, std::nullopt if imu_port==0, timeout, or stop/EOF.
   */
  std::optional<ImuData> read_imu(uint32_t timeout_ms = 1000);

  std::optional<DeviceInfo> device_info() const;
  std::optional<DeviceStatus> device_status() const;
  std::optional<float> temperature() const;

  const ReaderConfig& config() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rs_lidar
