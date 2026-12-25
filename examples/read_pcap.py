import argparse
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser(description="Read frames from a RoboSense PCAP file.")
    parser.add_argument("pcap", help="Path to the .pcap file")
    parser.add_argument("--lidar-type", default="RSE1", help="LiDAR model (default: RSE1)")
    parser.add_argument("--max-distance", type=float, default=50.0, help="Distance filter (m)")
    parser.add_argument("--rate", type=float, default=1.0, help="PCAP replay speed multiplier")
    args = parser.parse_args()

    with LidarReader(
        args.lidar_type,
        pcap=args.pcap,
        pcap_rate=args.rate,
        max_distance=args.max_distance,
    ) as reader:
        for frame in reader:
            pts = frame.xyzi
            print(f"seq={frame.seq:4d}  points={len(frame):6d}  ts={frame.timestamp:.3f}  shape={pts.shape}")


if __name__ == "__main__":
    main()
