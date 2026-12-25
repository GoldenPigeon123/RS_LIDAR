from typing import Optional
import numpy as np
from numpy.typing import NDArray

class Frame:
    timestamp: float
    seq: int
    frame_id: str
    width: int
    height: int
    is_dense: bool
    def __init__(self) -> None: ...
    @property
    def xyzi(self) -> NDArray[np.float32]: ...
    @property
    def xyz(self) -> NDArray[np.float32]: ...
    def __len__(self) -> int: ...

class ReaderConfig:
    lidar_type: str
    pcap_path: str
    msop_port: int
    difop_port: int
    frame_id: str
    pcap_rate: float
    pcap_repeat: bool
    min_distance: float
    max_distance: float
    drop_invalid: bool
    max_queue_size: int
    def __init__(self) -> None: ...

class DeviceInfo:
    valid: bool
    sn: str
    mac: str
    top_version: str
    bottom_version: str
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

class DeviceStatus:
    valid: bool
    voltage: float

class LidarReader:
    def __init__(self, config: ReaderConfig) -> None: ...
    def start(self) -> None: ...
    def stop(self) -> None: ...
    @property
    def is_running(self) -> bool: ...
    @property
    def has_error(self) -> bool: ...
    @property
    def last_error(self) -> str: ...
    def read(self, timeout_ms: int = 1000) -> Optional[Frame]: ...
    def device_info(self) -> Optional[DeviceInfo]: ...
    def device_status(self) -> Optional[DeviceStatus]: ...
    def temperature(self) -> Optional[float]: ...
