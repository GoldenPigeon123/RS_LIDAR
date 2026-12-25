#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "rs_lidar/frame.hpp"
#include "rs_lidar/reader.hpp"

namespace py = pybind11;

namespace {

py::array_t<float> frame_to_view(py::object self_obj, py::ssize_t cols) {
  const auto& frame = self_obj.cast<const rs_lidar::Frame&>();
  const auto n = static_cast<py::ssize_t>(frame.points.size());

  const std::vector<py::ssize_t> shape = {n, cols};
  const std::vector<py::ssize_t> strides = {
      static_cast<py::ssize_t>(4 * sizeof(float)),
      static_cast<py::ssize_t>(sizeof(float)),
  };

  if (n == 0) {
    return py::array_t<float>(shape, strides);
  }

  // Zero-copy view: base=self_obj keeps Frame alive while the ndarray exists.
  const float* data_ptr = reinterpret_cast<const float*>(frame.points.data());
  py::array_t<float> arr(shape, strides, data_ptr, self_obj);
  arr.attr("flags").attr("writeable") = false;
  return arr;
}

template <typename T>
py::array_t<T> vector_to_readonly_view(py::object self_obj, const std::vector<T>& vec) {
  const auto n = static_cast<py::ssize_t>(vec.size());
  if (n == 0) {
    return py::array_t<T>({0});
  }
  py::array_t<T> arr({n}, {static_cast<py::ssize_t>(sizeof(T))}, vec.data(), self_obj);
  arr.attr("flags").attr("writeable") = false;
  return arr;
}

}  // namespace

PYBIND11_MODULE(_rs_lidar, m) {
  m.doc() = "Low-level pybind11 bindings for rs_lidar.";

  py::class_<rs_lidar::Frame>(m, "Frame")
      .def(py::init<>())
      .def_readonly("timestamp", &rs_lidar::Frame::timestamp)
      .def_readonly("seq", &rs_lidar::Frame::seq)
      .def_readonly("frame_id", &rs_lidar::Frame::frame_id)
      .def_readonly("width", &rs_lidar::Frame::width)
      .def_readonly("height", &rs_lidar::Frame::height)
      .def_readonly("is_dense", &rs_lidar::Frame::is_dense)
      .def_property_readonly("has_ring_time", &rs_lidar::Frame::has_ring_time)
      .def_property_readonly(
          "xyzi",
          [](py::object self_obj) { return frame_to_view(self_obj, 4); },
          "Read-only zero-copy NumPy view of shape (N, 4), dtype float32.")
      .def_property_readonly(
          "xyz",
          [](py::object self_obj) { return frame_to_view(self_obj, 3); },
          "Read-only zero-copy NumPy view of shape (N, 3), dtype float32.")
      .def_property_readonly(
          "rings",
          [](py::object self_obj) {
            const auto& frame = self_obj.cast<const rs_lidar::Frame&>();
            return vector_to_readonly_view(self_obj, frame.rings);
          },
          "Read-only zero-copy NumPy view of shape (N,), dtype uint16 (empty unless include_ring_time=True).")
      .def_property_readonly(
          "point_timestamps",
          [](py::object self_obj) {
            const auto& frame = self_obj.cast<const rs_lidar::Frame&>();
            return vector_to_readonly_view(self_obj, frame.point_timestamps);
          },
          "Read-only zero-copy NumPy view of shape (N,), dtype float64 (empty unless include_ring_time=True).")
      .def("__len__", &rs_lidar::Frame::size)
      .def("__repr__", [](const rs_lidar::Frame& f) {
        return "Frame(seq=" + std::to_string(f.seq) +
               ", points=" + std::to_string(f.size()) +
               ", timestamp=" + std::to_string(f.timestamp) +
               ", frame_id='" + f.frame_id + "')";
      });

  py::class_<rs_lidar::ImuData>(m, "ImuData")
      .def(py::init<>())
      .def_readonly("valid", &rs_lidar::ImuData::valid)
      .def_readonly("timestamp", &rs_lidar::ImuData::timestamp)
      .def_readonly("orientation_x", &rs_lidar::ImuData::orientation_x)
      .def_readonly("orientation_y", &rs_lidar::ImuData::orientation_y)
      .def_readonly("orientation_z", &rs_lidar::ImuData::orientation_z)
      .def_readonly("orientation_w", &rs_lidar::ImuData::orientation_w)
      .def_readonly("angular_velocity_x", &rs_lidar::ImuData::angular_velocity_x)
      .def_readonly("angular_velocity_y", &rs_lidar::ImuData::angular_velocity_y)
      .def_readonly("angular_velocity_z", &rs_lidar::ImuData::angular_velocity_z)
      .def_readonly("linear_acceleration_x", &rs_lidar::ImuData::linear_acceleration_x)
      .def_readonly("linear_acceleration_y", &rs_lidar::ImuData::linear_acceleration_y)
      .def_readonly("linear_acceleration_z", &rs_lidar::ImuData::linear_acceleration_z)
      .def("__repr__", [](const rs_lidar::ImuData& imu) {
        return "ImuData(ts=" + std::to_string(imu.timestamp) +
               ", gyro=(" + std::to_string(imu.angular_velocity_x) + ", " +
               std::to_string(imu.angular_velocity_y) + ", " +
               std::to_string(imu.angular_velocity_z) + ")" +
               ", acc=(" + std::to_string(imu.linear_acceleration_x) + ", " +
               std::to_string(imu.linear_acceleration_y) + ", " +
               std::to_string(imu.linear_acceleration_z) + "))";
      });

  py::class_<rs_lidar::ReaderConfig>(m, "ReaderConfig")
      .def(py::init<>())
      .def_readwrite("lidar_type", &rs_lidar::ReaderConfig::lidar_type)
      .def_readwrite("pcap_path", &rs_lidar::ReaderConfig::pcap_path)
      .def_readwrite("msop_port", &rs_lidar::ReaderConfig::msop_port)
      .def_readwrite("difop_port", &rs_lidar::ReaderConfig::difop_port)
      .def_readwrite("imu_port", &rs_lidar::ReaderConfig::imu_port)
      .def_readwrite("host_address", &rs_lidar::ReaderConfig::host_address)
      .def_readwrite("group_address", &rs_lidar::ReaderConfig::group_address)
      .def_readwrite("use_vlan", &rs_lidar::ReaderConfig::use_vlan)
      .def_readwrite("use_lidar_clock", &rs_lidar::ReaderConfig::use_lidar_clock)
      .def_readwrite("socket_recv_buf", &rs_lidar::ReaderConfig::socket_recv_buf)
      .def_readwrite("frame_id", &rs_lidar::ReaderConfig::frame_id)
      .def_readwrite("pcap_rate", &rs_lidar::ReaderConfig::pcap_rate)
      .def_readwrite("pcap_repeat", &rs_lidar::ReaderConfig::pcap_repeat)
      .def_readwrite("min_distance", &rs_lidar::ReaderConfig::min_distance)
      .def_readwrite("max_distance", &rs_lidar::ReaderConfig::max_distance)
      .def_readwrite("drop_invalid", &rs_lidar::ReaderConfig::drop_invalid)
      .def_readwrite("include_ring_time", &rs_lidar::ReaderConfig::include_ring_time)
      .def_readwrite("max_queue_size", &rs_lidar::ReaderConfig::max_queue_size)
      .def_readwrite("max_imu_queue_size", &rs_lidar::ReaderConfig::max_imu_queue_size);

  py::class_<rs_lidar::DeviceInfo>(m, "DeviceInfo")
      .def_readonly("valid", &rs_lidar::DeviceInfo::valid)
      .def_readonly("sn", &rs_lidar::DeviceInfo::sn)
      .def_readonly("mac", &rs_lidar::DeviceInfo::mac)
      .def_readonly("top_version", &rs_lidar::DeviceInfo::top_version)
      .def_readonly("bottom_version", &rs_lidar::DeviceInfo::bottom_version)
      .def_readonly("x", &rs_lidar::DeviceInfo::x)
      .def_readonly("y", &rs_lidar::DeviceInfo::y)
      .def_readonly("z", &rs_lidar::DeviceInfo::z)
      .def_readonly("qx", &rs_lidar::DeviceInfo::qx)
      .def_readonly("qy", &rs_lidar::DeviceInfo::qy)
      .def_readonly("qz", &rs_lidar::DeviceInfo::qz)
      .def_readonly("qw", &rs_lidar::DeviceInfo::qw);

  py::class_<rs_lidar::DeviceStatus>(m, "DeviceStatus")
      .def_readonly("valid", &rs_lidar::DeviceStatus::valid)
      .def_readonly("voltage", &rs_lidar::DeviceStatus::voltage);

  py::class_<rs_lidar::LidarReader>(m, "LidarReader")
      .def(py::init<rs_lidar::ReaderConfig>(), py::arg("config"))
      .def("start", &rs_lidar::LidarReader::start,
           py::call_guard<py::gil_scoped_release>())
      .def("stop", &rs_lidar::LidarReader::stop,
           py::call_guard<py::gil_scoped_release>())
      .def_property_readonly("is_running", &rs_lidar::LidarReader::is_running)
      .def_property_readonly("has_error", &rs_lidar::LidarReader::has_error)
      .def_property_readonly("last_error", &rs_lidar::LidarReader::last_error)
      .def("read", &rs_lidar::LidarReader::read,
           py::arg("timeout_ms") = 1000,
           py::call_guard<py::gil_scoped_release>())
      .def("read_imu", &rs_lidar::LidarReader::read_imu,
           py::arg("timeout_ms") = 1000,
           py::call_guard<py::gil_scoped_release>())
      .def("device_info", &rs_lidar::LidarReader::device_info)
      .def("device_status", &rs_lidar::LidarReader::device_status)
      .def("temperature", &rs_lidar::LidarReader::temperature);
}
