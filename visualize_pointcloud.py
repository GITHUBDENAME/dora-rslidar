#!/usr/bin/env python3
"""
Visualization tool for debugging point cloud transformation
Receives UDP point cloud and displays it with Open3D
"""

import socket
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R
import open3d as o3d
from point_cloud_pb2 import LidarPointCloud


def visualize_pointcloud(calibration_file="calibration.yaml"):
    # Load calibration
    with open(calibration_file, 'r') as f:
        calib = yaml.safe_load(f)

    trans = calib['translation']
    rot = calib['rotation']
    T = np.array([trans['x'], trans['y'], trans['z']])
    R_mat = R.from_euler('xyz', [rot['roll'], rot['pitch'], rot['yaw']])

    # UDP socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', 60021))
    sock.settimeout(2.0)

    print("[Visualizer] Waiting for point cloud data...")
    print("[Visualizer] Press Q to quit visualization")

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="LiDAR Point Cloud - Vehicle Frame")

    pcd = o3d.geometry.PointCloud()
    first_frame = True

    try:
        while True:
            try:
                data, _ = sock.recvfrom(65536)
                msg = LidarPointCloud()
                msg.ParseFromString(data)

                # Parse points
                data_array = np.array(msg.data, dtype=np.float32)
                num_points = len(data_array) // 4
                points = data_array.reshape(num_points, 4)[:, :3]

                # Transform to vehicle frame
                points_vehicle = R_mat.apply(points) + T

                # Update visualization
                pcd.points = o3d.utility.Vector3dVector(points_vehicle)
                pcd.paint_uniform_color([0.5, 0.5, 0.5])

                if first_frame:
                    vis.add_geometry(pcd)
                    # Add coordinate frame
                    coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0)
                    vis.add_geometry(coord_frame)
                    first_frame = False
                else:
                    vis.update_geometry(pcd)

                vis.poll_events()
                vis.update_renderer()

                print(f"[Visualizer] Points: {num_points}, Range: [{points_vehicle.min(axis=0)}, {points_vehicle.max(axis=0)}]")

            except socket.timeout:
                continue

    except KeyboardInterrupt:
        print("\n[Visualizer] Stopped by user")
    finally:
        vis.destroy_window()
        sock.close()


if __name__ == "__main__":
    visualize_pointcloud()
