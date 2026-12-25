# rs-lidar

轻量级、**零 PCL 依赖**的 RoboSense（速腾聚创）激光雷达 Python / C++ 读取库。  
基于官方 [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver) 构建，开箱即用，直接输出**零拷贝 NumPy `(N, 4) float32` 点云**，方便无缝接入 NumPy、PyTorch、Open3D、Rerun 等工具链。

![License](https://img.shields.io/badge/license-BSD--3--Clause-blue.svg)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)
![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB.svg)
![CI](https://github.com/GoldenPigeon123/RS_LIDAR/actions/workflows/ci.yml/badge.svg)

<img src="./doc/video/demo.gif" alt="点云效果演示" width="100%" />

---

## 为什么选择 v1.0？

- **零 PCL / VTK / Boost 依赖**：无需再从源码编译 PCL 1.15，安装和编译只需几秒。
- **不冗余拷贝官方驱动**：CMake `FetchContent` 自动拉取并锁定官方 `RoboSense-LiDAR/rs_driver`（当前 `v1.5.20`）。
- **零拷贝 NumPy 输出**：内部点云直接采用紧凑 `float32[N, 4]`（`x, y, z, intensity`）内存布局，Python 端 `frame.xyzi` 和 `frame.xyz` 均为只读零拷贝视图（生命周期安全）。
- **干净的现代 API**：支持 `with` 上下文管理器和 `for frame in reader:` 迭代，**无需手动释放点云内存**；阻塞读取和停止自动释放 GIL。
- **安全且低延迟**：非法参数抛异常（不再 `exit(-1)`），析构自动 `stop()`，有界队列丢旧保新防止内存堆积。
- **可视化解耦**：采集库只专注把点云吐干净，可视化交给 Open3D / Rerun（见 `examples/`）。

> 历史版本（旧版 PCL `rs_viewer` 与 `rs_driver_update`）保留在 `main` 分支，供需要参考的同学查阅。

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

如需运行可视化示例或测试：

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

### Python 在线采集

```python
from rs_lidar import LidarReader

with LidarReader("RSE1", msop_port=6699, difop_port=7788) as reader:
    for frame in reader:
        pts = frame.xyzi
        # 直接喂给 PyTorch / Open3D / NumPy ...
```

### 可视化（Open3D / Rerun）

```bash
python examples/view_open3d.py data/outdoor.pcap --lidar-type RSE1
python examples/view_rerun.py data/outdoor.pcap --lidar-type RSE1
```

更多示例见 [`examples/`](./examples/)：
- [`examples/read_pcap.py`](./examples/read_pcap.py) — 命令行回放 PCAP
- [`examples/read_online.py`](./examples/read_online.py) — 在线实时接收
- [`examples/view_open3d.py`](./examples/view_open3d.py) — Open3D 实时显示
- [`examples/view_rerun.py`](./examples/view_rerun.py) — Rerun 实时/远程显示
- [`examples/read_pcap.cpp`](./examples/read_pcap.cpp) — C++ 示例

---

## API 速览

### `LidarReader`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `lidar_type` | `"RSE1"` | 雷达型号（见下方支持列表） |
| `pcap` | `None` | 传入 `.pcap` 路径则为离线回放；留空为在线采集 |
| `msop_port` | `6699` | MSOP 数据端口 |
| `difop_port` | `7788` | DIFOP 配置端口 |
| `frame_id` | `"rslidar"` | 帧坐标系名称 |
| `pcap_rate` | `1.0` | PCAP 回放倍速（需 `> 0`） |
| `pcap_repeat` | `False` | 是否循环回放 PCAP |
| `min_distance` | `0.0` | 最小距离过滤（米，`<= 0` 关闭） |
| `max_distance` | `0.0` | 最大距离过滤（米，`<= 0` 关闭） |
| `drop_invalid` | `True` | 自动丢弃 `NaN` / `Inf` 点 |
| `max_queue_size` | `16` | 内部缓冲队列上限（满了丢弃最旧帧） |

常用方法与属性：
- `start()` / `stop()`：启停读取线程（推荐使用 `with` 自动管理）
- `read(timeout_ms=1000) -> Frame | None`：阻塞等待一帧点云
- `is_running` / `has_error` / `last_error`：运行与错误状态
- `device_info()` / `device_status()` / `temperature()`：实时查询设备信息

### `Frame`

- `xyzi`：`np.ndarray` `(N, 4)` `float32`，只读零拷贝视图
- `xyz`：`np.ndarray` `(N, 3)` `float32`，与 `xyzi` 共享内存的只读视图
- `timestamp`：`float`，帧时间戳（秒）
- `seq`：`int`，帧序号
- `frame_id`：`str`，坐标系 ID
- `width` / `height` / `is_dense`：点云维度与有效性标记
- `len(frame)`：当前帧点数

### 支持的雷达型号

`RS16`、`RS32`、`RSBP`、`RSHELIOS`、`RSHELIOS_16P`、`RS48`、`RS80`、`RS128`、`RSP48`、`RSP80`、`RSP128`、`RSM1`、`RSM1_JUMBO`、`RSM2`、`RSM3`、`RSE1`、`RSMX`、`RSAIRY`。

---

## 目录结构

```text
RS_LIDAR/
├── CMakeLists.txt             # 统一 CMake 构建（FetchContent 拉取 rs_driver）
├── pyproject.toml             # scikit-build-core Python 打包配置
├── include/rs_lidar/
│   ├── frame.hpp              # 紧凑 16 字节 PointXYZI 与 Frame 定义
│   └── reader.hpp             # ReaderConfig 与 LidarReader 接口（PIMPL）
├── src/
│   └── reader.cpp             # 核心实现（封装 rs_driver、过滤、有界队列）
├── python/
│   ├── bindings.cpp           # pybind11 零拷贝绑定（释放 GIL）
│   └── rs_lidar/
│       ├── __init__.py        # Pythonic 封装（with / iterator）
│       └── _rs_lidar.pyi      # 类型提示
├── examples/                  # Python & C++ 使用示例（含 Open3D / Rerun）
├── tests/
│   └── test_python.py         # pytest 端到端测试
└── .github/workflows/ci.yml   # GitHub Actions CI
```

---

## 测试

```bash
pip install ".[test]"
pytest -v
```

---

## 致谢与协议

<img src="./doc/img/RobosenseLogo.png" alt="RoboSense Logo" width="220" />

- 本仓库由**浙江财经大学信息技术与人工智能学院 9106 实验室点云组**维护（[GitHub](https://github.com/GoldenPigeon123)）。
- 底层驱动集成自 RoboSense 官方 [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver)，遵循 **BSD 3-Clause** 许可证，详见 [LICENSE](./LICENSE)。
