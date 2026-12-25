"""Minimal Rerun visualizer (cross-platform, supports remote SSH viewing).

Install: pip install rerun-sdk
"""
import argparse
import rerun as rr
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("pcap", nargs="?", help="Optional PCAP file path (omit for live LiDAR)")
    parser.add_argument("--lidar-type", default="RSE1")
    parser.add_argument("--max-distance", type=float, default=20.0)
    args = parser.parse_args()

    rr.init("rs_lidar_viewer", spawn=True)

    with LidarReader(args.lidar_type, pcap=args.pcap, max_distance=args.max_distance) as reader:
        for frame in reader:
            rr.set_time_seconds("lidar_time", frame.timestamp)
            rr.log(
                "lidar/points",
                rr.Points3D(frame.xyz, radii=0.03),
            )


if __name__ == "__main__":
    main()
