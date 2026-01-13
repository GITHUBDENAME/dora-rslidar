#!/usr/bin/env python3
"""
Test script to verify rslidar_sdk Protobuf-UDP output
Run this independently to check if point cloud data is being received
"""

import socket
import numpy as np
from point_cloud_pb2 import LidarPointCloud


def test_udp_reception():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', 60021))
    sock.settimeout(5.0)

    print("[Test] Listening on UDP port 60021...")
    print("[Test] Make sure rslidar_sdk is running with Protobuf-UDP enabled")
    print("[Test] Waiting for data (5 second timeout)...\n")

    try:
        data, addr = sock.recvfrom(65536)
        print(f"[Test] Received {len(data)} bytes from {addr}")

        # Parse Protobuf
        msg = LidarPointCloud()
        msg.ParseFromString(data)

        print(f"[Test] Timestamp: {msg.timestamp}")
        print(f"[Test] Sequence: {msg.seq}")
        print(f"[Test] Frame ID: {msg.frame_id}")
        print(f"[Test] Height: {msg.height}")
        print(f"[Test] Width: {msg.width}")
        print(f"[Test] Is Dense: {msg.is_dense}")
        print(f"[Test] Data length: {len(msg.data)}")

        # Parse points
        data_array = np.array(msg.data, dtype=np.float32)
        num_points = len(data_array) // 4
        points = data_array.reshape(num_points, 4)

        print(f"[Test] Number of points: {num_points}")
        print(f"[Test] First 5 points (x, y, z, intensity):")
        print(points[:5])

        print("\n[Test] SUCCESS - Point cloud received and parsed correctly!")

    except socket.timeout:
        print("[Test] TIMEOUT - No data received")
        print("[Test] Check:")
        print("  1. Is rslidar_sdk running?")
        print("  2. Is config.yaml configured for Protobuf-UDP?")
        print("  3. Is send_point_cloud_proto: true?")
        print("  4. Is point_cloud_send_port: 60021?")

    except Exception as e:
        print(f"[Test] ERROR: {e}")
        import traceback
        traceback.print_exc()

    finally:
        sock.close()


if __name__ == "__main__":
    test_udp_reception()
