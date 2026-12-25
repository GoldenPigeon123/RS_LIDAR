# rs-lidar

[中文](./README.md) | **English**

Lightweight, **PCL-free** Python & C++ reader for RoboSense LiDARs.  
Built on the official [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver), it outputs **zero-copy NumPy `(N, 4) float32` point clouds**, with optional per-point `ring` / `timestamp`, IMU streaming, multi-LiDAR networking parameters, and a ready-to-use CLI.

![License](https://img.shields.io/badge/license-BSD--3--Clause-blue.svg)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)
![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB.svg)
![CI](https://github.com/GoldenPigeon123/RS_LIDAR/actions/workflows/ci.yml/badge.svg)

<img src="./doc/video/demo.gif" alt="Point cloud demo" width="100%" />

---

## Highlights

- **Zero PCL / VTK / Boost**: compiles in seconds; no more building PCL from source.
- **No vendored driver bloat**: CMake `FetchContent` pulls the official `RoboSense-LiDAR/rs_driver` (`v1.5.20`).
- **Zero-copy NumPy views**: `frame.xyzi` `(N, 4) float32` and `frame.xyz` `(N, 3) float32` share memory safely with lifetime management (no manual `freePointCloud()`).
- **Optional SLAM essentials**: `include_ring_time=True` exposes zero-copy `frame.rings` (`uint16`) and `frame.point_timestamps` (`float64`); `imu_port > 0` enables `reader.read_imu()` for LiDARs with built-in IMU (e.g. E1R, Airy).
- **Multi-LiDAR ready**: exposes `host_address`, `group_address`, `use_vlan`, `use_lidar_clock`, and `socket_recv_buf`.
- **Decoupled visualization**: ships minimal Open3D and Rerun examples plus a built-in `rs-lidar` CLI.

> The legacy v0.3.8 codebase (with the old C++ PCL viewer) is archived at tag [`v0.3.8-legacy`](https://github.com/GoldenPigeon123/RS_LIDAR/releases/tag/v0.3.8-legacy).

---

## Install

System requirement on Ubuntu/Debian:

```bash
sudo apt-get update && sudo apt-get install -y libpcap-dev cmake g++
```

Install the Python package (builds automatically with `scikit-build-core`):

```bash
git clone https://github.com/GoldenPigeon123/RS_LIDAR.git
cd RS_LIDAR
pip install .
```

Optional extras:

```bash
pip install ".[viz]"   # open3d & rerun-sdk
pip install ".[test]"  # pytest
```

Standalone C++ build:

```bash
cmake -B build -DRS_LIDAR_BUILD_EXAMPLES=ON
cmake --build build -j$(nproc)
./build/read_pcap data/outdoor.pcap RSE1
```

---

## Quick Start

### Python (PCAP & live streaming)

```python
from rs_lidar import LidarReader

with LidarReader("RSE1", pcap="data/outdoor.pcap", max_distance=50.0) as reader:
    for frame in reader:
        xyzi = frame.xyzi  # (N, 4) float32, read-only zero-copy view
        xyz = frame.xyz    # (N, 3) float32, shares memory with xyzi
        print(f"seq={frame.seq}, points={len(frame)}, ts={frame.timestamp:.3f}")
```

With per-point `ring` / `timestamp` and IMU:

```python
with LidarReader("RSE1", msop_port=6699, difop_port=7788, imu_port=6688, include_ring_time=True) as reader:
    frame = reader.read()
    imu = reader.read_imu(timeout_ms=50)
    if frame is not None:
        rings = frame.rings                     # (N,) uint16
        point_ts = frame.point_timestamps       # (N,) float64
```

### CLI (`rs-lidar`)

```bash
rs-lidar info data/outdoor.pcap --lidar-type RSE1
rs-lidar convert data/outdoor.pcap -o out_npz --ring-time
rs-lidar view data/outdoor.pcap --backend rerun   # or --backend open3d
```

See [`examples/`](./examples/) for `read_pcap.py`, `read_online.py`, `read_imu.py`, `to_pytorch.py`, `save_npz.py`, `view_open3d.py`, `view_rerun.py`, and `read_pcap.cpp`.

---

## Supported LiDAR Models

`RS16`, `RS32`, `RSBP`, `RSHELIOS`, `RSHELIOS_16P`, `RS48`, `RS80`, `RS128`, `RSP48`, `RSP80`, `RSP128`, `RSM1`, `RSM1_JUMBO`, `RSM2`, `RSM3`, `RSE1`, `RSMX`, `RSAIRY`.

---

## Tests

```bash
pip install ".[test]"
pytest -v
```

---

## Acknowledgements & License

<img src="./doc/img/RobosenseLogo.png" alt="RoboSense Logo" width="220" />

- **Authors**: Zhang Zhongqian (张忠谦), Li Huaiyuan (李怀苑) · Contact: `2789632062@qq.com`
- Maintained by the **Point Cloud Team, Lab 9106, Zhejiang University of Finance & Economics** ([GitHub](https://github.com/GoldenPigeon123)).
- Built on RoboSense's official [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver) under the **BSD 3-Clause License**. See [LICENSE](./LICENSE).
