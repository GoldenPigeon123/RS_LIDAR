"""Example: feed zero-copy NumPy point cloud frames directly into PyTorch."""
import argparse
import torch
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("pcap", help="Path to .pcap file")
    parser.add_argument("--lidar-type", default="RSE1")
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()

    with LidarReader(args.lidar_type, pcap=args.pcap, pcap_rate=100.0, max_distance=50.0) as reader:
        for frame in reader:
            # frame.xyzi is read-only; copy() makes it writeable before torch.from_numpy
            tensor = torch.from_numpy(frame.xyzi.copy()).to(args.device)
            print(f"seq={frame.seq:4d}  tensor={tuple(tensor.shape)}  dtype={tensor.dtype}  device={tensor.device}")


if __name__ == "__main__":
    main()
