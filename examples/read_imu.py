"""Example: read both point cloud frames and IMU samples (e.g., E1R / Airy)."""
import argparse
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--lidar-type", default="RSE1")
    parser.add_argument("--pcap", default=None, help="Optional PCAP file path")
    parser.add_argument("--imu-port", type=int, default=6688, help="IMU UDP port (e.g. 6688)")
    parser.add_argument("--msop-port", type=int, default=6699)
    parser.add_argument("--difop-port", type=int, default=7788)
    args = parser.parse_args()

    with LidarReader(
        args.lidar_type,
        pcap=args.pcap,
        msop_port=args.msop_port,
        difop_port=args.difop_port,
        imu_port=args.imu_port,
    ) as reader:
        print("Listening for frames and IMU... press Ctrl+C to stop.")
        try:
            while reader.is_running:
                frame = reader.read(timeout_ms=100)
                if frame is not None:
                    print(f"[CLOUD] seq={frame.seq} points={len(frame)} ts={frame.timestamp:.3f}")
                imu = reader.read_imu(timeout_ms=10)
                if imu is not None:
                    print(f"[IMU]   {imu}")
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
