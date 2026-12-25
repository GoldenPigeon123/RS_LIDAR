"""Example: export PCAP frames (with optional ring/timestamp) to compressed .npz files."""
import argparse
from pathlib import Path
import numpy as np
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("pcap", help="Path to .pcap file")
    parser.add_argument("-o", "--output", default="out_frames", help="Output directory")
    parser.add_argument("--lidar-type", default="RSE1")
    parser.add_argument("--ring-time", action="store_true", help="Include rings & point timestamps")
    args = parser.parse_args()

    out_dir = Path(args.output)
    out_dir.mkdir(parents=True, exist_ok=True)

    with LidarReader(
        args.lidar_type,
        pcap=args.pcap,
        pcap_rate=100.0,
        include_ring_time=args.ring_time,
    ) as reader:
        for frame in reader:
            payload = {
                "xyzi": frame.xyzi,
                "timestamp": np.float64(frame.timestamp),
                "seq": np.uint32(frame.seq),
            }
            if frame.has_ring_time:
                payload["rings"] = frame.rings
                payload["point_timestamps"] = frame.point_timestamps
            np.savez_compressed(out_dir / f"{frame.seq:06d}.npz", **payload)
            print(f"saved {frame.seq:06d}.npz ({len(frame)} pts)")


if __name__ == "__main__":
    main()
