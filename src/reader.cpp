#include "rs_lidar/reader.hpp"

#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/common/error_code.hpp>
#include <rs_driver/driver/driver_param.hpp>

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

}  // namespace

struct LidarReader::Impl {
  explicit Impl(ReaderConfig cfg) : config(std::move(cfg)) {
    if (config.max_queue_size == 0) {
      config.max_queue_size = 1;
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

  void start() {
    std::lock_guard<std::mutex> lock(driver_mtx);
    if (is_running.load()) {
      return;
    }

    rsl::RSDriverParam param;
    param.lidar_type = lidar_type;
    param.frame_id = config.frame_id;
    param.input_param.msop_port = config.msop_port;
    param.input_param.difop_port = config.difop_port;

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

    {
      std::lock_guard<std::mutex> lock(queue_mtx);
      while (!ready_queue.empty()) {
        ready_queue.pop();
      }
    }
    {
      std::lock_guard<std::mutex> lock(err_mtx);
      last_error.clear();
    }
    has_error.store(false);
    eof.store(false);

    driver = std::make_unique<Driver>();
    driver->regPointCloudCallback(
        [this]() { return std::make_shared<Frame>(); },
        [this](std::shared_ptr<Frame> msg) { on_frame(std::move(msg)); });
    driver->regExceptionCallback(
        [this](const rsl::Error& err) { on_error(err); });

    if (!driver->init(param)) {
      driver.reset();
      throw std::runtime_error("Failed to initialize RoboSense rs_driver.");
    }
    is_running.store(true);
    if (!driver->start()) {
      is_running.store(false);
      driver.reset();
      throw std::runtime_error("Failed to start RoboSense rs_driver.");
    }
  }

  void stop() noexcept {
    std::lock_guard<std::mutex> lock(driver_mtx);
    if (!is_running.exchange(false)) {
      return;
    }
    cv.notify_all();
    // on_frame/on_error never acquire driver_mtx, so stopping driver threads cannot deadlock.
    if (driver) {
      driver->stop();
      driver.reset();
    }
    cv.notify_all();
  }

  void on_frame(std::shared_ptr<Frame> msg) {
    if (!msg) {
      return;
    }

    if (config.drop_invalid || min_dist_sq > 0.0f || max_dist_sq > 0.0f) {
      auto& pts = msg->points;
      const bool drop_invalid = config.drop_invalid;
      const float min_sq = min_dist_sq;
      const float max_sq = max_dist_sq;

      auto new_end = std::remove_if(pts.begin(), pts.end(), [=](const PointXYZI& p) {
        if (drop_invalid &&
            (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))) {
          return true;
        }
        if (min_sq > 0.0f || max_sq > 0.0f) {
          const float d2 = p.x * p.x + p.y * p.y + p.z * p.z;
          if (min_sq > 0.0f && d2 < min_sq) return true;
          if (max_sq > 0.0f && d2 > max_sq) return true;
        }
        return false;
      });
      pts.erase(new_end, pts.end());
      msg->width = static_cast<uint32_t>(pts.size());
      msg->height = 1;
      msg->is_dense = drop_invalid;
    }

    {
      std::lock_guard<std::mutex> lock(queue_mtx);
      while (ready_queue.size() >= config.max_queue_size) {
        ready_queue.pop();  // Drop oldest frame to keep latency bounded.
      }
      ready_queue.push(std::move(msg));
    }
    cv.notify_one();
  }

  void on_error(const rsl::Error& err) {
    if (err.error_code == rsl::ERRCODE_PCAPEXIT) {
      eof.store(true);
      cv.notify_all();
      return;
    }
    if (err.error_code_type == rsl::ErrCodeType::ERROR_CODE) {
      {
        std::lock_guard<std::mutex> lock(err_mtx);
        last_error = err.toString();
      }
      has_error.store(true);
      cv.notify_all();
    }
  }

  std::optional<Frame> read(uint32_t timeout_ms) {
    std::unique_lock<std::mutex> lock(queue_mtx);
    const auto deadline = std::chrono::milliseconds(timeout_ms);
    cv.wait_for(lock, deadline, [this] {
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

  using Driver = rsl::LidarDriver<Frame>;

  ReaderConfig config;
  rsl::LidarType lidar_type;
  float min_dist_sq = 0.0f;
  float max_dist_sq = 0.0f;

  mutable std::mutex driver_mtx;
  std::unique_ptr<Driver> driver;

  std::atomic<bool> is_running{false};
  std::atomic<bool> has_error{false};
  std::atomic<bool> eof{false};

  mutable std::mutex err_mtx;
  std::string last_error;

  std::mutex queue_mtx;
  std::condition_variable cv;
  std::queue<std::shared_ptr<Frame>> ready_queue;
};

LidarReader::LidarReader(ReaderConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

LidarReader::~LidarReader() = default;
LidarReader::LidarReader(LidarReader&&) noexcept = default;
LidarReader& LidarReader::operator=(LidarReader&&) noexcept = default;

void LidarReader::start() {
  if (!impl_) {
    throw std::runtime_error("LidarReader has been moved from.");
  }
  impl_->start();
}

void LidarReader::stop() noexcept {
  if (impl_) {
    impl_->stop();
  }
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
  if (!impl_) {
    return std::nullopt;
  }
  return impl_->read(timeout_ms);
}

std::optional<DeviceInfo> LidarReader::device_info() const {
  if (!impl_) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->driver_mtx);
  if (!impl_->driver) {
    return std::nullopt;
  }
  rsl::DeviceInfo raw;
  if (!impl_->driver->getDeviceInfo(raw)) {
    return std::nullopt;
  }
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

std::optional<DeviceStatus> LidarReader::device_status() const {
  if (!impl_) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->driver_mtx);
  if (!impl_->driver) {
    return std::nullopt;
  }
  rsl::DeviceStatus raw;
  if (!impl_->driver->getDeviceStatus(raw)) {
    return std::nullopt;
  }
  DeviceStatus out;
  out.valid = raw.state;
  out.voltage = raw.voltage;
  return out;
}

std::optional<float> LidarReader::temperature() const {
  if (!impl_) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->driver_mtx);
  if (!impl_->driver) {
    return std::nullopt;
  }
  float temp = 0.0f;
  if (!impl_->driver->getTemperature(temp)) {
    return std::nullopt;
  }
  return temp;
}

const ReaderConfig& LidarReader::config() const noexcept {
  return impl_->config;
}

}  // namespace rs_lidar
