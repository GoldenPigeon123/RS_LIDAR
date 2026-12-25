"""Command-line tool for inspecting, converting, and viewing RoboSense PCAPs."""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

from . import LidarReader


def _cmd_info(args: argparse.Namespace) -> int:
    frames = 0
    total_points = 0
    first_ts = None
    last_ts = None

    with LidarReader(
        args.lidar_type,
        pcap=args.pcap,
        pcap_rate=args.rate,
        msop_port=args.msop_port,
        difop_port=args.difop_port,
    ) as reader:
        for frame in reader:
            frames += 1
            total_points += len(frame)
            if first_ts is None:
                first_ts = frame.timestamp
            last_ts = frame.timestamp

    print(f"PCAP      : {args.pcap}")
    print(f"LiDAR     : {args.lidar_type}")
    print(f"Frames    : {frames}")
    print(f"Points    : {total_points} (avg {total_points / frames:.1f}/frame)" if frames else "Points    : 0")
    if first_ts is not None and last_ts is not None:
        print(f"Duration  : {max(0.0, last_ts - first_ts):.3f} s")
    return 0


def _cmd_convert(args: argparse.Namespace) -> int:
    out_dir = Path(args.output)
    out_dir.mkdir(parents=True, exist_ok=True)

    count = 0
    with LidarReader(
        args.lidar_type,
        pcap=args.pcap,
        pcap_rate=args.rate,
        msop_port=args.msop_port,
        difop_port=args.difop_port,
        min_distance=args.min_distance,
        max_distance=args.max_distance,
        include_ring_time=args.ring_time,
    ) as reader:
        for frame in reader:
            if args.max_frames and count >= args.max_frames:
                break
            stem = f"{frame.seq:06d}"
            if args.format == "npy":
                np.save(out_dir / f"{stem}.npy", frame.xyzi)
            else:
                payload = {
                    "xyzi": frame.xyzi,
                    "timestamp": np.float64(frame.timestamp),
                    "seq": np.uint32(frame.seq),
                }
                if frame.has_ring_time:
                    payload["rings"] = frame.rings
                    payload["point_timestamps"] = frame.point_timestamps
                np.savez_compressed(out_dir / f"{stem}.npz", **payload)
            count += 1

    print(f"Saved {count} frame(s) to {out_dir}")
    return 0


def _cmd_view(args: argparse.Namespace) -> int:
    pcap = None if args.pcap == "-" else args.pcap
    if args.backend == "open3d":
        try:
            import open3d as o3d
        except ImportError:
            print('open3d not installed. Run: pip install "rs-lidar[viz]"', file=sys.stderr)
            return 1

        vis = o3d.visualization.Visualizer()
        vis.create_window(window_name="rs-lidar - Open3D")
        pcd = o3d.geometry.PointCloud()
        first = True
        try:
            with LidarReader(args.lidar_type, pcap=pcap, max_distance=args.max_distance) as reader:
                for frame in reader:
                    pcd.points = o3d.utility.Vector3dVector(frame.xyz.astype(np.float64, copy=False))
                    if first:
                        vis.add_geometry(pcd)
                        first = False
                    else:
                        vis.update_geometry(pcd)
                    if not vis.poll_events():
                        break
                    vis.update_renderer()
        finally:
            vis.destroy_window()
        return 0

    try:
        import rerun as rr
    except ImportError:
        print('rerun-sdk not installed. Run: pip install "rs-lidar[viz]"', file=sys.stderr)
        return 1

    rr.init("rs_lidar", spawn=True)
    with LidarReader(args.lidar_type, pcap=pcap, max_distance=args.max_distance) as reader:
        for frame in reader:
            rr.set_time_seconds("lidar_time", frame.timestamp)
            rr.log("lidar/points", rr.Points3D(frame.xyz, radii=0.03))
    return 0


def _add_common(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--lidar-type", default="RSE1", help="LiDAR model (default: RSE1)")
    parser.add_argument("--msop-port", type=int, default=6699)
    parser.add_argument("--difop-port", type=int, default=7788)
    parser.add_argument("--rate", type=float, default=100.0, help="PCAP replay speed (default: 100)")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rs-lidar", description="RoboSense LiDAR CLI utility.")
    sub = parser.add_subparsers(dest="command", required=True)

    p_info = sub.add_parser("info", help="Show summary statistics for a PCAP file.")
    p_info.add_argument("pcap", help="Path to .pcap file")
    _add_common(p_info)
    p_info.set_defaults(func=_cmd_info)

    p_conv = sub.add_parser("convert", help="Export PCAP frames to .npz or .npy files.")
    p_conv.add_argument("pcap", help="Path to .pcap file")
    p_conv.add_argument("-o", "--output", required=True, help="Output directory")
    p_conv.add_argument("--format", choices=["npz", "npy"], default="npz")
    p_conv.add_argument("--min-distance", type=float, default=0.0)
    p_conv.add_argument("--max-distance", type=float, default=0.0)
    p_conv.add_argument("--ring-time", action="store_true", help="Include ring and point timestamps")
    p_conv.add_argument("--max-frames", type=int, default=0, help="Stop after N frames (0 = all)")
    _add_common(p_conv)
    p_conv.set_defaults(func=_cmd_convert)

    p_view = sub.add_parser("view", help="Visualize a PCAP file (or '-' for live LiDAR).")
    p_view.add_argument("pcap", nargs="?", default="-", help="PCAP path or '-' for live stream")
    p_view.add_argument("--backend", choices=["open3d", "rerun"], default="open3d")
    p_view.add_argument("--max-distance", type=float, default=20.0)
    _add_common(p_view)
    p_view.set_defaults(func=_cmd_view)

    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
