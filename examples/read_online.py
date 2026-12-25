import argparse
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser(description="Stream live frames from a RoboSense LiDAR.")
    parser.add_argument("--lidar-type", default="RSE1", help="LiDAR model (default: RSE1)")
    parser.add_argument("--msop-port", type=int, default=6699)
    parser.add_argument("--difop-port", type=int, default=7788)
    parser.add_argument("--max-distance", type=float, default=50.0)
    args = parser.parse_args()

    with LidarReader(
        args.lidar_type,
        msop_port=args.msop_port,
        difop_port=args.difop_port,
        max_distance=args.max_distance,
    ) as reader:
        print("Streaming... press Ctrl+C to stop.")
        try:
            for frame in reader:
                print(f"seq={frame.seq:4d}  points={len(frame):6d}  ts={frame.timestamp:.3f}")
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
