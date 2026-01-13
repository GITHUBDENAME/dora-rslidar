#!/usr/bin/env python3
"""
LiDAR Input Node - Receives point cloud from rslidar_sdk via Protobuf-UDP
Transforms from LiDAR frame to vehicle frame and outputs to Dora
"""

import socket
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R
from dora import Node
import pyarrow as pa
from point_cloud_pb2 import LidarPointCloud


class LidarInputNode:
    def __init__(self, calibration_file="calibration.yaml"):
        # Load calibration parameters
        with open(calibration_file, 'r') as f:
            calib = yaml.safe_load(f)

        trans = calib['translation']
        rot = calib['rotation']

        self.T_lidar_to_vehicle = np.array([trans['x'], trans['y'], trans['z']])
        self.R_lidar_to_vehicle = R.from_euler('xyz', [rot['roll'], rot['pitch'], rot['yaw']])

        # UDP socket for receiving point cloud
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 60021))
        self.sock.settimeout(1.0)  # 1 second timeout

        print(f"[LidarInputNode] Listening on UDP port 60021")
        print(f"[LidarInputNode] Calibration: T={self.T_lidar_to_vehicle}, R={[rot['roll'], rot['pitch'], rot['yaw']]}")

    def parse_protobuf_points(self, msg):
        """Extract point cloud from Protobuf message"""
        # LidarPointCloud format: data is flat array [x1,y1,z1,i1, x2,y2,z2,i2, ...]
        # where i is intensity (we ignore it for now)
        data = np.array(msg.data, dtype=np.float32)

        # Reshape to (N, 4) where columns are [x, y, z, intensity]
        num_points = len(data) // 4
        points_with_intensity = data.reshape(num_points, 4)

        # Extract only xyz
        points = points_with_intensity[:, :3]

        return points

    def transform_points(self, points):
        """Transform points from LiDAR frame to vehicle frame"""
        points_transformed = self.R_lidar_to_vehicle.apply(points) + self.T_lidar_to_vehicle
        return points_transformed

    def run(self, dora_node: Node):
        """Main loop"""
        while True:
            try:
                # Receive UDP data
                data, addr = self.sock.recvfrom(65536)

                # Parse Protobuf message
                msg = LidarPointCloud()
                msg.ParseFromString(data)

                # Extract points
                points_lidar = self.parse_protobuf_points(msg)

                if len(points_lidar) == 0:
                    continue

                # Transform to vehicle frame
                points_vehicle = self.transform_points(points_lidar)

                # Flatten for PyArrow serialization
                points_flat = points_vehicle.flatten()

                # Send to Dora
                dora_node.send_output("vehicle_pointcloud", pa.array(points_flat))

                print(f"[LidarInputNode] Received {len(points_vehicle)} points, timestamp={msg.timestamp}")

            except socket.timeout:
                continue
            except Exception as e:
                print(f"[LidarInputNode] Error: {e}")
                import traceback
                traceback.print_exc()


if __name__ == "__main__":
    node = LidarInputNode()
    dora_node = Node()
    node.run(dora_node)
