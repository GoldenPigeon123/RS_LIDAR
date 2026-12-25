from pathlib import Path
import numpy as np
import pytest

from rs_lidar import LidarReader
from rs_lidar.cli import main as cli_main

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
    assert not frame.has_ring_time
    assert frame.rings.shape == (0,)
    assert frame.point_timestamps.shape == (0,)

    # Verify ndarray remains valid after deleting the Frame wrapper.
    snapshot = xyz.copy()
    del frame, frames
    assert np.array_equal(xyz, snapshot)


def test_read_pcap_with_ring_and_point_timestamps():
    with LidarReader(
        "RSE1",
        pcap=SAMPLE_PCAP,
        pcap_rate=100.0,
        max_distance=50.0,
        include_ring_time=True,
    ) as reader:
        frame = reader.read(timeout_ms=2000)

    assert frame is not None
    assert frame.has_ring_time
    rings = frame.rings
    pts_ts = frame.point_timestamps

    assert rings.dtype == np.uint16 and rings.shape == (len(frame),)
    assert pts_ts.dtype == np.float64 and pts_ts.shape == (len(frame),)
    assert not rings.flags.writeable
    assert not pts_ts.flags.writeable

    snap_rings = rings.copy()
    del frame
    assert np.array_equal(rings, snap_rings)


def test_network_config_and_imu_disabled():
    reader = LidarReader(
        "RSE1",
        pcap=SAMPLE_PCAP,
        pcap_rate=100.0,
        host_address="0.0.0.0",
        group_address="0.0.0.0",
        use_vlan=False,
        use_lidar_clock=False,
        socket_recv_buf=262144,
        imu_port=0,
    )
    assert reader.config.socket_recv_buf == 262144
    with reader:
        assert reader.read_imu(timeout_ms=10) is None
        frame = reader.read(timeout_ms=2000)
        assert frame is not None


def test_cli_info_and_convert(tmp_path: Path, capsys):
    assert cli_main(["info", str(SAMPLE_PCAP), "--lidar-type", "RSE1"]) == 0
    out = capsys.readouterr().out
    assert "Frames" in out and "Points" in out

    out_dir = tmp_path / "npz"
    assert (
        cli_main(
            [
                "convert",
                str(SAMPLE_PCAP),
                "-o",
                str(out_dir),
                "--ring-time",
                "--max-frames",
                "2",
            ]
        )
        == 0
    )
    files = sorted(out_dir.glob("*.npz"))
    assert len(files) == 2
    data = np.load(files[0])
    assert {"xyzi", "timestamp", "seq", "rings", "point_timestamps"} <= set(data.files)
    assert data["xyzi"].dtype == np.float32
    assert data["rings"].dtype == np.uint16
