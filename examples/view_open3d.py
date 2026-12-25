"""Minimal Open3D visualizer (replaces the old heavy C++ PCL viewer).

Install: pip install open3d
"""
import argparse
import numpy as np
import open3d as o3d
from rs_lidar import LidarReader


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("pcap", nargs="?", help="Optional PCAP file path (omit for live LiDAR)")
    parser.add_argument("--lidar-type", default="RSE1")
    parser.add_argument("--max-distance", type=float, default=20.0)
    args = parser.parse_args()

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="rs_lidar - Open3D Viewer")
    pcd = o3d.geometry.PointCloud()
    first = True

    try:
        with LidarReader(args.lidar_type, pcap=args.pcap, max_distance=args.max_distance) as reader:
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


if __name__ == "__main__":
    main()
