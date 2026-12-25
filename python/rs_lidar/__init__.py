from __future__ import annotations

from pathlib import Path
from typing import Iterator, Optional, Union

from ._rs_lidar import (
    DeviceInfo,
    DeviceStatus,
    Frame,
    ImuData,
    LidarReader as _LidarReader,
    ReaderConfig,
)

__version__ = "1.1.0"

SUPPORTED_LIDAR_TYPES = (
    "RS16",
    "RS32",
    "RSBP",
    "RSHELIOS",
    "RSHELIOS_16P",
    "RS48",
    "RS80",
    "RS128",
    "RSP48",
    "RSP80",
    "RSP128",
    "RSM1",
    "RSM1_JUMBO",
    "RSM2",
    "RSM3",
    "RSE1",
    "RSMX",
    "RSAIRY",
)


class LidarReader:
    """Lightweight RoboSense LiDAR reader producing zero-copy NumPy frames.

    Example:
        >>> with LidarReader("RSE1", pcap="sample.pcap") as reader:
        ...     for frame in reader:
        ...         pts = frame.xyzi  # np.ndarray, (N, 4), float32
    """

    def __init__(
        self,
        lidar_type: str = "RSE1",
        *,
        pcap: Optional[Union[str, Path]] = None,
        msop_port: int = 6699,
        difop_port: int = 7788,
        imu_port: int = 0,
        host_address: str = "0.0.0.0",
        group_address: str = "0.0.0.0",
        use_vlan: bool = False,
        use_lidar_clock: bool = False,
        socket_recv_buf: int = 106496,
        frame_id: str = "rslidar",
        pcap_rate: float = 1.0,
        pcap_repeat: bool = False,
        min_distance: float = 0.0,
        max_distance: float = 0.0,
        drop_invalid: bool = True,
        include_ring_time: bool = False,
        max_queue_size: int = 16,
        max_imu_queue_size: int = 256,
    ) -> None:
        cfg = ReaderConfig()
        cfg.lidar_type = lidar_type
        cfg.pcap_path = str(pcap) if pcap is not None else ""
        cfg.msop_port = msop_port
        cfg.difop_port = difop_port
        cfg.imu_port = imu_port
        cfg.host_address = host_address
        cfg.group_address = group_address
        cfg.use_vlan = use_vlan
        cfg.use_lidar_clock = use_lidar_clock
        cfg.socket_recv_buf = socket_recv_buf
        cfg.frame_id = frame_id
        cfg.pcap_rate = pcap_rate
        cfg.pcap_repeat = pcap_repeat
        cfg.min_distance = min_distance
        cfg.max_distance = max_distance
        cfg.drop_invalid = drop_invalid
        cfg.include_ring_time = include_ring_time
        cfg.max_queue_size = max_queue_size
        cfg.max_imu_queue_size = max_imu_queue_size
        self._config = cfg
        self._reader = _LidarReader(cfg)

    def start(self) -> None:
        self._reader.start()

    def stop(self) -> None:
        self._reader.stop()

    @property
    def is_running(self) -> bool:
        return self._reader.is_running

    @property
    def has_error(self) -> bool:
        return self._reader.has_error

    @property
    def last_error(self) -> str:
        return self._reader.last_error

    @property
    def config(self) -> ReaderConfig:
        return self._config

    def read(self, timeout_ms: int = 1000) -> Optional[Frame]:
        return self._reader.read(timeout_ms)

    def read_imu(self, timeout_ms: int = 1000) -> Optional[ImuData]:
        return self._reader.read_imu(timeout_ms)

    def device_info(self) -> Optional[DeviceInfo]:
        return self._reader.device_info()

    def device_status(self) -> Optional[DeviceStatus]:
        return self._reader.device_status()

    def temperature(self) -> Optional[float]:
        return self._reader.temperature()

    def __enter__(self) -> "LidarReader":
        self.start()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.stop()

    def __iter__(self) -> Iterator[Frame]:
        while True:
            frame = self.read()
            if frame is None:
                break
            yield frame


__all__ = [
    "__version__",
    "SUPPORTED_LIDAR_TYPES",
    "LidarReader",
    "ReaderConfig",
    "Frame",
    "ImuData",
    "DeviceInfo",
    "DeviceStatus",
]
