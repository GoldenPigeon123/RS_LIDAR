# rs-lidar

**中文** | [English](./README.en.md)

轻量级、**零 PCL 依赖**的 RoboSense（速腾聚创）激光雷达 Python / C++ 读取库。  
基于官方 [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver) 构建，开箱即用，直接输出**零拷贝 NumPy `(N, 4) float32` 点云**，支持可选逐点 `ring` / `timestamp`、内置 IMU 读取、多雷达网络参数以及 `rs-lidar` 命令行工具。

![License](https://img.shields.io/badge/license-BSD--3--Clause-blue.svg)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)
![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB.svg)
![CI](https://github.com/GoldenPigeon123/RS_LIDAR/actions/workflows/ci.yml/badge.svg)

<img src="./doc/video/demo.gif" alt="点云效果演示" width="100%" />

---

## 为什么选择 v1.1？

- **零 PCL / VTK / Boost 依赖**：无需再从源码编译 PCL，安装和编译只需几秒（wheel 仅 ~200 KB）。
- **不冗余拷贝官方驱动**：CMake `FetchContent` 自动拉取并锁定官方 `RoboSense-LiDAR/rs_driver`（当前 `v1.5.20`）。
- **零拷贝 NumPy 输出**：内部点云直接采用紧凑 `float32[N, 4]`（`x, y, z, intensity`）布局，`frame.xyzi` / `frame.xyz` 均为只读零拷贝视图（生命周期安全，无需手动 `freePointCloud()`）。
- **按需支持 SLAM 常用数据**：`include_ring_time=True` 时零拷贝暴露 `frame.rings`（`uint16`）与 `frame.point_timestamps`（`float64`）；`imu_port > 0` 时可通过 `read_imu()` 获取 E1R / Airy 等雷达内置 IMU。
- **多雷达友好**：透传 `host_address`、`group_address`、`use_vlan`、`use_lidar_clock`、`socket_recv_buf`。
- **自带 CLI 工具**：装完即可 `rs-lidar info` / `convert` / `view`。
- **可视化解耦**：核心库不绑图形依赖，可视化交给 Open3D / Rerun。

> 旧版（v0.3.8，含 C++ PCL 可视化与 `rs_driver_update`）已归档在标签 [`v0.3.8-legacy`](https://github.com/GoldenPigeon123/RS_LIDAR/releases/tag/v0.3.8-legacy)。

---

## 环境要求

- Linux（Ubuntu 22.04+ 已测试）
- `libpcap-dev`、`cmake >= 3.18`、支持 C++17 的编译器（如 `g++ >= 9`）
- Python `>= 3.9`

```bash
sudo apt-get update && sudo apt-get install -y libpcap-dev cmake g++
```

---

## 快速安装

### Python 包（推荐）

```bash
git clone https://github.com/GoldenPigeon123/RS_LIDAR.git
cd RS_LIDAR
pip install .
```

可选依赖组：

```bash
pip install ".[viz]"   # 安装 open3d 和 rerun-sdk
pip install ".[test]"  # 安装 pytest
```

### C++ 独立构建

```bash
cmake -B build -DRS_LIDAR_BUILD_EXAMPLES=ON
cmake --build build -j$(nproc)
./build/read_pcap data/outdoor.pcap RSE1
```

---

## 快速上手

### Python 读取 PCAP

```python
from rs_lidar import LidarReader

with LidarReader("RSE1", pcap="data/outdoor.pcap", max_distance=50.0) as reader:
    for frame in reader:
        xyzi = frame.xyzi   # np.ndarray, shape=(N, 4), dtype=float32 (零拷贝)
        xyz = frame.xyz     # np.ndarray, shape=(N, 3), dtype=float32 (共享内存视图)
        print(f"seq={frame.seq}, points={len(frame)}, ts={frame.timestamp:.3f}")
```

### 在线采集 + `ring` / 逐点时间 + IMU

```python
from rs_lidar import LidarReader

with LidarReader(
    "RSE1",
    msop_port=6699,
    difop_port=7788,
    imu_port=6688,
    include_ring_time=True,
) as reader:
    frame = reader.read()
    imu = reader.read_imu(timeout_ms=50)
    if frame is not None:
        rings = frame.rings                     # (N,) uint16 零拷贝视图
        point_ts = frame.point_timestamps       # (N,) float64 零拷贝视图
```

### 命令行工具 `rs-lidar`

```bash
rs-lidar info data/outdoor.pcap --lidar-type RSE1
rs-lidar convert data/outdoor.pcap -o out_npz --ring-time
rs-lidar view data/outdoor.pcap --backend rerun   # 或 --backend open3d
```

更多示例见 [`examples/`](./examples/)：
- [`read_pcap.py`](./examples/read_pcap.py) — 命令行回放 PCAP
- [`read_online.py`](./examples/read_online.py) — 在线实时接收
- [`read_imu.py`](./examples/read_imu.py) — 同时读取点云与 IMU
- [`to_pytorch.py`](./examples/to_pytorch.py) — 转 PyTorch Tensor 示例
- [`save_npz.py`](./examples/save_npz.py) — 批量导出 `.npz`
- [`view_open3d.py`](./examples/view_open3d.py) — Open3D 实时显示
- [`view_rerun.py`](./examples/view_rerun.py) — Rerun 实时/远程显示
- [`read_pcap.cpp`](./examples/read_pcap.cpp) — C++ 示例

---

## API 速览

### `LidarReader` 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `lidar_type` | `"RSE1"` | 雷达型号（见下方支持列表） |
| `pcap` | `None` | 传入 `.pcap` 路径为离线回放；留空为在线采集 |
| `msop_port` | `6699` | MSOP 数据端口 |
| `difop_port` | `7788` | DIFOP 配置端口 |
| `imu_port` | `0` | IMU 数据端口（`0` 关闭，`> 0` 启用 `read_imu()`） |
| `host_address` | `"0.0.0.0"` | 本机网卡 IP（多雷达场景） |
| `group_address` | `"0.0.0.0"` | 组播地址 |
| `use_vlan` | `False` | 是否启用 VLAN |
| `use_lidar_clock` | `False` | 是否使用雷达内部时钟 |
| `socket_recv_buf` | `106496` | UDP 接收缓冲区大小（字节） |
| `frame_id` | `"rslidar"` | 帧坐标系名称 |
| `pcap_rate` | `1.0` | PCAP 回放倍速（需 `> 0`） |
| `pcap_repeat` | `False` | 是否循环回放 PCAP |
| `min_distance` / `max_distance` | `0.0` | 距离过滤范围（米，`<= 0` 关闭） |
| `drop_invalid` | `True` | 自动丢弃 `NaN` / `Inf` 点 |
| `include_ring_time` | `False` | 是否同时填充 `rings` 和 `point_timestamps` |
| `max_queue_size` | `16` | 点云队列上限（满了丢最旧帧） |
| `max_imu_queue_size` | `256` | IMU 队列上限（满了丢最旧样本） |

### `Frame`

- `xyzi`：`(N, 4)` `float32` 只读零拷贝视图
- `xyz`：`(N, 3)` `float32` 与 `xyzi` 共享内存的只读视图
- `rings`：`(N,)` `uint16` 只读零拷贝视图（`include_ring_time=True` 时有效）
- `point_timestamps`：`(N,)` `float64` 只读零拷贝视图（`include_ring_time=True` 时有效）
- `has_ring_time`：`bool`，当前帧是否含线束号与逐点时间
- `timestamp` / `seq` / `frame_id` / `width` / `height` / `is_dense` / `len(frame)`

### 支持的雷达型号

`RS16`、`RS32`、`RSBP`、`RSHELIOS`、`RSHELIOS_16P`、`RS48`、`RS80`、`RS128`、`RSP48`、`RSP80`、`RSP128`、`RSM1`、`RSM1_JUMBO`、`RSM2`、`RSM3`、`RSE1`、`RSMX`、`RSAIRY`。

---

## 测试

```bash
pip install ".[test]"
pytest -v
```

---

## 致谢与协议

<img src="./doc/img/RobosenseLogo.png" alt="RoboSense Logo" width="220" />

- **作者**：张忠谦、李怀苑（联系邮箱：`2789632062@qq.com`）
- 本仓库由**浙江财经大学信息技术与人工智能学院 9106 实验室点云组**维护（[GitHub](https://github.com/GoldenPigeon123)）。
- 底层驱动集成自 RoboSense 官方 [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver)，遵循 **BSD 3-Clause** 许可证，详见 [LICENSE](./LICENSE)。
