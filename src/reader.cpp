#include "rs_lidar/reader.hpp"

#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/common/error_code.hpp>
#include <rs_driver/driver/driver_param.hpp>
#include <rs_driver/msg/imu_data_msg.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace rs_lidar {
namespace {

namespace rsl = robosense::lidar;
namespace fs = std::filesystem;

struct PointXYZIRT {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float intensity = 0.0f;
  uint16_t ring = 0;
  double timestamp = 0.0;
};

struct RawCloudXYZIRT {
  using PointT = PointXYZIRT;
  using VectorT = std::vector<PointT>;

  uint32_t height = 0;
  uint32_t width = 0;
  bool is_dense = false;
  double timestamp = 0.0;
  uint32_t seq = 0;
  std::string frame_id;
  VectorT points;
};

rsl::LidarType parse_lidar_type(const std::string& type) {
  static const std::unordered_map<std::string, rsl::LidarType> kMap = {
      {"RS16", rsl::LidarType::RS16},
      {"RS32", rsl::LidarType::RS32},
      {"RSBP", rsl::LidarType::RSBP},
      {"RSHELIOS", rsl::LidarType::RSHELIOS},
      {"RSHELIOS_16P", rsl::LidarType::RSHELIOS_16P},
      {"RS48", rsl::LidarType::RS48},
      {"RS80", rsl::LidarType::RS80},
      {"RS128", rsl::LidarType::RS128},
      {"RSP48", rsl::LidarType::RSP48},
      {"RSP80", rsl::LidarType::RSP80},
      {"RSP128", rsl::LidarType::RSP128},
      {"RSM1", rsl::LidarType::RSM1},
      {"RSM1_JUMBO", rsl::LidarType::RSM1_JUMBO},
      {"RSM2", rsl::LidarType::RSM2},
      {"RSM3", rsl::LidarType::RSM3},
      {"RSE1", rsl::LidarType::RSE1},
      {"RSMX", rsl::LidarType::RSMX},
      {"RSAIRY", rsl::LidarType::RSAIRY},
  };

  auto it = kMap.find(type);
  if (it == kMap.end()) {
    throw std::invalid_argument(
        "Unsupported lidar_type: '" + type +
        "'. Supported: RS16, RS32, RSBP, RSHELIOS, RSHELIOS_16P, RS48, RS80, "
        "RS128, RSP48, RSP80, RSP128, RSM1, RSM1_JUMBO, RSM2, RSM3, RSE1, RSMX, RSAIRY.");
  }
  return it->second;
}

template <std::size_t N>
std::string format_hex(const uint8_t (&bytes)[N], const char* sep) {
  std::string out;
  char buf[4];
  for (std::size_t i = 0; i < N; ++i) {
    if (i > 0 && sep[0] != '\0') {
      out += sep;
    }
    std::snprintf(buf, sizeof(buf), "%02X", bytes[i]);
    out += buf;
  }
  return out;
}

template <std::size_t N>
std::string format_version(const uint8_t (&bytes)[N]) {
  return format_hex(bytes, ".");
}

DeviceInfo convert_device_info(const rsl::DeviceInfo& raw) {
  DeviceInfo out;
  out.valid = raw.state;
  out.sn = format_hex(raw.sn, "");
  out.mac = format_hex(raw.mac, ":");
  out.top_version = format_version(raw.top_ver);
  out.bottom_version = format_version(raw.bottom_ver);
  out.x = raw.x;
  out.y = raw.y;
  out.z = raw.z;
  out.qx = raw.qx;
  out.qy = raw.qy;
  out.qz = raw.qz;
  out.qw = raw.qw;
  return out;
}

DeviceStatus convert_device_status(const rsl::DeviceStatus& raw) {
  DeviceStatus out;
  out.valid = raw.state;
  out.voltage = raw.voltage;
  return out;
}

}  // namespace

struct LidarReader::Impl {
  using DriverXYZI = rsl::LidarDriver<Frame>;
  using DriverXYZIRT = rsl::LidarDriver<RawCloudXYZIRT>;

  explicit Impl(ReaderConfig cfg) : config(std::move(cfg)) {
    if (config.max_queue_size == 0) {
      config.max_queue_size = 1;
    }
    if (config.max_imu_queue_size == 0) {
      config.max_imu_queue_size = 1;
    }
    if (config.min_distance > 0.0f && config.max_distance > 0.0f &&
        config.min_distance >= config.max_distance) {
      throw std::invalid_argument("min_distance must be smaller than max_distance.");
    }
    if (config.pcap_rate <= 0.0f) {
      throw std::invalid_argument("pcap_rate must be positive.");
    }
    min_dist_sq = config.min_distance > 0.0f
                      ? config.min_distance * config.min_distance
                      : 0.0f;
    max_dist_sq = config.max_distance > 0.0f
                      ? config.max_distance * config.max_distance
                      : 0.0f;
    // Validate lidar_type up front so errors surface immediately.
    lidar_type = parse_lidar_type(config.lidar_type);
  }

  ~Impl() { stop(); }

  bool should_drop(float x, float y, float z) const noexcept {
    if (config.drop_invalid &&
        (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))) {
      return true;
    }
    if (min_dist_sq > 0.0f || max_dist_sq > 0.0f) {
      const float d2 = x * x + y * y + z * z;
      if (min_dist_sq > 0.0f && d2 < min_dist_sq) return true;
      if (max_dist_sq > 0.0f && d2 > max_dist_sq) return true;
    }
    return false;
  }

  rsl::RSDriverParam build_driver_param() const {
    rsl::RSDriverParam param;
    param.lidar_type = lidar_type;
    param.frame_id = config.frame_id;
    param.decoder_param.use_lidar_clock = config.use_lidar_clock;
    param.input_param.msop_port = config.msop_port;
    param.input_param.difop_port = config.difop_port;
    param.input_param.imu_port = config.imu_port;
    param.input_param.host_address = config.host_address;
    param.input_param.group_address = config.group_address;
    param.input_param.use_vlan = config.use_vlan;
    param.input_param.socket_recv_buf = config.socket_recv_buf;

    if (!config.pcap_path.empty()) {
      if (!fs::exists(config.pcap_path)) {
        throw std::invalid_argument("PCAP file does not exist: " + config.pcap_path);
      }
      param.input_type = rsl::InputType::PCAP_FILE;
      param.input_param.pcap_path = config.pcap_path;
      param.input_param.pcap_rate = config.pcap_rate;
      param.input_param.pcap_repeat = config.pcap_repeat;
    } else {
      param.input_type = rsl::InputType::ONLINE_LIDAR;
    }
    return param;
  }

  void start() {
    std::lock_guard<std::mutex> lock(driver_mtx);
    if (is_running.load()) {
      return;
    }

    const rsl::RSDriverParam param = build_driver_param();

    {
      std::lock_guard<std::mutex> qlock(queue_mtx);
      while (!ready_queue.empty()) ready_queue.pop();
    }
    {
      std::lock_guard<std::mutex> ilock(imu_mtx);
      while (!imu_queue.empty()) imu_queue.pop();
    }
    {
      std::lock_guard<std::mutex> elock(err_mtx);
      last_error.clear();
    }
    has_error.store(false);
    eof.store(false);

    if (config.include_ring_time) {
      driver_rt = std::make_unique<DriverXYZIRT>();
      driver_rt->regPointCloudCallback(
          []() { return std::make_shared<RawCloudXYZIRT>(); },
          [this](std::shared_ptr<RawCloudXYZIRT> msg) { on_frame_rt(std::move(msg)); });
      driver_rt->regExceptionCallback(
          [this](const rsl::Error& err) { on_error(err); });
      if (config.imu_port > 0) {
        driver_rt->regImuDataCallback(
            []() { return std::make_shared<rsl::ImuData>(); },
            [this](const std::shared_ptr<rsl::ImuData>& msg) { on_imu(msg); });
      }
      if (!driver_rt->init(param)) {
        driver_rt.reset();
        throw std::runtime_error("Failed to initialize RoboSense rs_driver.");
      }
      is_running.store(true);
      if (!driver_rt->start()) {
        is_running.store(false);
        driver_rt.reset();
        throw std::runtime_error("Failed to start RoboSense rs_driver.");
      }
    } else {
      driver_xyzi = std::make_unique<DriverXYZI>();
      driver_xyzi->regPointCloudCallback(
          []() { return std::make_shared<Frame>(); },
          [this](std::shared_ptr<Frame> msg) { on_frame_xyzi(std::move(msg)); });
      driver_xyzi->regExceptionCallback(
          [this](const rsl::Error& err) { on_error(err); });
      if (config.imu_port > 0) {
        driver_xyzi->regImuDataCallback(
            []() { return std::make_shared<rsl::ImuData>(); },
            [this](const std::shared_ptr<rsl::ImuData>& msg) { on_imu(msg); });
      }
      if (!driver_xyzi->init(param)) {
        driver_xyzi.reset();
        throw std::runtime_error("Failed to initialize RoboSense rs_driver.");
      }
      is_running.store(true);
      if (!driver_xyzi->start()) {
        is_running.store(false);
        driver_xyzi.reset();
        throw std::runtime_error("Failed to start RoboSense rs_driver.");
      }
    }
  }

  void stop() noexcept {
    std::lock_guard<std::mutex> lock(driver_mtx);
    if (!is_running.exchange(false)) {
      return;
    }
    cv.notify_all();
    imu_cv.notify_all();
    // Callbacks never acquire driver_mtx, so stopping driver threads cannot deadlock.
    if (driver_xyzi) {
      driver_xyzi->stop();
      driver_xyzi.reset();
    }
    if (driver_rt) {
      driver_rt->stop();
      driver_rt.reset();
    }
    cv.notify_all();
    imu_cv.notify_all();
  }

  void push_frame(std::shared_ptr<Frame> msg) {
    {
      std::lock_guard<std::mutex> lock(queue_mtx);
      while (ready_queue.size() >= config.max_queue_size) {
        ready_queue.pop();  // Drop oldest frame to keep latency bounded.
      }
      ready_queue.push(std::move(msg));
    }
    cv.notify_one();
  }

  void on_frame_xyzi(std::shared_ptr<Frame> msg) {
    if (!msg) return;

    if (config.drop_invalid || min_dist_sq > 0.0f || max_dist_sq > 0.0f) {
      auto& pts = msg->points;
      auto new_end = std::remove_if(pts.begin(), pts.end(), [this](const PointXYZI& p) {
        return should_drop(p.x, p.y, p.z);
      });
      pts.erase(new_end, pts.end());
      msg->width = static_cast<uint32_t>(pts.size());
      msg->height = 1;
      msg->is_dense = config.drop_invalid;
    }
    push_frame(std::move(msg));
  }

  void on_frame_rt(std::shared_ptr<RawCloudXYZIRT> raw) {
    if (!raw) return;

    auto msg = std::make_shared<Frame>();
    msg->timestamp = raw->timestamp;
    msg->seq = raw->seq;
    msg->frame_id = std::move(raw->frame_id);

    const std::size_t n = raw->points.size();
    msg->points.reserve(n);
    msg->rings.reserve(n);
    msg->point_timestamps.reserve(n);

    for (const auto& p : raw->points) {
      if (should_drop(p.x, p.y, p.z)) {
        continue;
      }
      msg->points.push_back(PointXYZI{p.x, p.y, p.z, p.intensity});
      msg->rings.push_back(p.ring);
      msg->point_timestamps.push_back(p.timestamp);
    }

    msg->width = static_cast<uint32_t>(msg->points.size());
    msg->height = 1;
    msg->is_dense = config.drop_invalid;
    push_frame(std::move(msg));
  }

  void on_imu(const std::shared_ptr<rsl::ImuData>& raw) {
    if (!raw || !raw->state) return;

    ImuData sample;
    sample.valid = raw->state;
    sample.timestamp = raw->timestamp;
    sample.orientation_x = raw->orientation_x;
    sample.orientation_y = raw->orientation_y;
    sample.orientation_z = raw->orientation_z;
    sample.orientation_w = raw->orientation_w;
    sample.angular_velocity_x = raw->angular_velocity_x;
    sample.angular_velocity_y = raw->angular_velocity_y;
    sample.angular_velocity_z = raw->angular_velocity_z;
    sample.linear_acceleration_x = raw->linear_acceleration_x;
    sample.linear_acceleration_y = raw->linear_acceleration_y;
    sample.linear_acceleration_z = raw->linear_acceleration_z;

    {
      std::lock_guard<std::mutex> lock(imu_mtx);
      while (imu_queue.size() >= config.max_imu_queue_size) {
        imu_queue.pop();
      }
      imu_queue.push(sample);
    }
    imu_cv.notify_one();
  }

  void on_error(const rsl::Error& err) {
    if (err.error_code == rsl::ERRCODE_PCAPEXIT) {
      eof.store(true);
      cv.notify_all();
      imu_cv.notify_all();
      return;
    }
    if (err.error_code_type == rsl::ErrCodeType::ERROR_CODE) {
      {
        std::lock_guard<std::mutex> lock(err_mtx);
        last_error = err.toString();
      }
      has_error.store(true);
      cv.notify_all();
      imu_cv.notify_all();
    }
  }

  std::optional<Frame> read(uint32_t timeout_ms) {
    std::unique_lock<std::mutex> lock(queue_mtx);
    cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] {
      return !ready_queue.empty() || !is_running.load() || eof.load() || has_error.load();
    });

    if (ready_queue.empty()) {
      return std::nullopt;
    }
    std::shared_ptr<Frame> msg = std::move(ready_queue.front());
    ready_queue.pop();
    lock.unlock();

    return std::move(*msg);
  }

  std::optional<ImuData> read_imu(uint32_t timeout_ms) {
    if (config.imu_port == 0) {
      return std::nullopt;
    }
    std::unique_lock<std::mutex> lock(imu_mtx);
    imu_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] {
      return !imu_queue.empty() || !is_running.load() || eof.load() || has_error.load();
    });

    if (imu_queue.empty()) {
      return std::nullopt;
    }
    ImuData sample = imu_queue.front();
    imu_queue.pop();
    return sample;
  }

  ReaderConfig config;
  rsl::LidarType lidar_type;
  float min_dist_sq = 0.0f;
  float max_dist_sq = 0.0f;

  mutable std::mutex driver_mtx;
  std::unique_ptr<DriverXYZI> driver_xyzi;
  std::unique_ptr<DriverXYZIRT> driver_rt;

  std::atomic<bool> is_running{false};
  std::atomic<bool> has_error{false};
  std::atomic<bool> eof{false};

  mutable std::mutex err_mtx;
  std::string last_error;

  std::mutex queue_mtx;
  std::condition_variable cv;
  std::queue<std::shared_ptr<Frame>> ready_queue;

  std::mutex imu_mtx;
  std::condition_variable imu_cv;
  std::queue<ImuData> imu_queue;
};

LidarReader::LidarReader(ReaderConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

LidarReader::~LidarReader() = default;
LidarReader::LidarReader(LidarReader&&) noexcept = default;
LidarReader& LidarReader::operator=(LidarReader&&) noexcept = default;

void LidarReader::start() {
  if (!impl_) throw std::runtime_error("LidarReader has been moved from.");
  impl_->start();
}

void LidarReader::stop() noexcept {
  if (impl_) impl_->stop();
}

bool LidarReader::is_running() const noexcept {
  return impl_ && impl_->is_running.load();
}

bool LidarReader::has_error() const noexcept {
  return impl_ && impl_->has_error.load();
}

std::string LidarReader::last_error() const {
  if (!impl_) return {};
  std::lock_guard<std::mutex> lock(impl_->err_mtx);
  return impl_->last_error;
}

std::optional<Frame> LidarReader::read(uint32_t timeout_ms) {
  return impl_ ? impl_->read(timeout_ms) : std::nullopt;
}

std::optional<ImuData> LidarReader::read_imu(uint32_t timeout_ms) {
  return impl_ ? impl_->read_imu(timeout_ms) : std::nullopt;
}

std::optional<DeviceInfo> LidarReader::device_info() const {
  if (!impl_) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->driver_mtx);
  rsl::DeviceInfo raw;
  bool ok = false;
  if (impl_->driver_xyzi) ok = impl_->driver_xyzi->getDeviceInfo(raw);
  else if (impl_->driver_rt) ok = impl_->driver_rt->getDeviceInfo(raw);
  return ok ? std::optional<DeviceInfo>(convert_device_info(raw)) : std::nullopt;
}

std::optional<DeviceStatus> LidarReader::device_status() const {
  if (!impl_) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->driver_mtx);
  rsl::DeviceStatus raw;
  bool ok = false;
  if (impl_->driver_xyzi) ok = impl_->driver_xyzi->getDeviceStatus(raw);
  else if (impl_->driver_rt) ok = impl_->driver_rt->getDeviceStatus(raw);
  return ok ? std::optional<DeviceStatus>(convert_device_status(raw)) : std::nullopt;
}

std::optional<float> LidarReader::temperature() const {
  if (!impl_) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->driver_mtx);
  float temp = 0.0f;
  bool ok = false;
  if (impl_->driver_xyzi) ok = impl_->driver_xyzi->getTemperature(temp);
  else if (impl_->driver_rt) ok = impl_->driver_rt->getTemperature(temp);
  return ok ? std::optional<float>(temp) : std::nullopt;
}

const ReaderConfig& LidarReader::config() const noexcept {
  return impl_->config;
}

}  // namespace rs_lidar
