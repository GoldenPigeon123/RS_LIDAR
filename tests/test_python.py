from pathlib import Path
import numpy as np
import pytest

from rs_lidar import LidarReader

SAMPLE_PCAP = Path(__file__).resolve().parent.parent / "data" / "outdoor.pcap"


def test_invalid_lidar_type_raises():
    with pytest.raises(ValueError, match="Unsupported lidar_type"):
        LidarReader("NOT_A_LIDAR")


def test_missing_pcap_raises():
    reader = LidarReader("RSE1", pcap="/tmp/definitely_missing_12345.pcap")
    with pytest.raises(ValueError, match="does not exist"):
        reader.start()


def test_read_pcap_zero_copy_and_lifetime():
    assert SAMPLE_PCAP.exists(), f"Missing sample pcap: {SAMPLE_PCAP}"

    frames = []
    with LidarReader(
        "RSE1",
        pcap=SAMPLE_PCAP,
        pcap_rate=100.0,
        max_distance=50.0,
    ) as reader:
        for frame in reader:
            frames.append(frame)
            if len(frames) >= 3:
                break

    assert len(frames) >= 1
    frame = frames[0]
    xyzi = frame.xyzi
    xyz = frame.xyz

    assert xyzi.dtype == np.float32
    assert xyzi.ndim == 2 and xyzi.shape[1] == 4
    assert xyzi.shape[0] == len(frame) > 0
    assert xyz.shape == (len(frame), 3)
    assert np.shares_memory(xyzi, xyz)
    assert np.isfinite(xyz).all()
    assert not xyzi.flags.writeable

    # Verify ndarray remains valid after deleting the Frame wrapper.
    snapshot = xyz.copy()
    del frame, frames
    assert np.array_equal(xyz, snapshot)
