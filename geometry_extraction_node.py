#!/usr/bin/env python3
"""
Geometry Extraction Node - Extracts geometric obstacles from accumulated point clouds
Implements the core algorithm: plane extraction + OBB clustering
"""

import time
import numpy as np
import pyarrow as pa
from dora import Node
from typing import List, Dict, Tuple
import open3d as o3d


class GeometryExtractionNode:
    def __init__(self,
                 accumulation_time: float = 3.0,
                 voxel_size: float = 0.02,
                 plane_distance_threshold: float = 0.03,
                 cluster_eps: float = 0.05,
                 cluster_min_points: int = 50,
                 max_obstacles: int = 50,
                 safety_margin: float = 0.08):
        """
        Initialize geometry extraction node

        Args:
            accumulation_time: Time to accumulate point clouds (seconds)
            voxel_size: Voxel size for downsampling (meters)
            plane_distance_threshold: RANSAC plane distance threshold (meters)
            cluster_eps: DBSCAN clustering distance (meters)
            cluster_min_points: Minimum points per cluster
            max_obstacles: Maximum number of obstacles to output
            safety_margin: Safety margin to add to obstacles (meters)
        """
        self.accumulation_time = accumulation_time
        self.voxel_size = voxel_size
        self.plane_distance_threshold = plane_distance_threshold
        self.cluster_eps = cluster_eps
        self.cluster_min_points = cluster_min_points
        self.max_obstacles = max_obstacles
        self.safety_margin = safety_margin

        # State
        self.is_building = False
        self.accumulated_points = []
        self.start_time = None

        print("[GeometryExtraction] Node initialized")
        print(f"  Accumulation time: {accumulation_time}s")
        print(f"  Voxel size: {voxel_size}m")
        print(f"  Max obstacles: {max_obstacles}")
        print(f"  Safety margin: {safety_margin}m")

    def start_accumulation(self):
        """Start accumulating point clouds"""
        self.is_building = True
        self.accumulated_points = []
        self.start_time = time.time()
        print("[GeometryExtraction] Started accumulation")

    def add_pointcloud(self, points: np.ndarray):
        """Add a point cloud frame to accumulation"""
        if not self.is_building:
            return

        self.accumulated_points.append(points)
        elapsed = time.time() - self.start_time
        print(f"[GeometryExtraction] Accumulated frame {len(self.accumulated_points)}, "
              f"points: {len(points)}, elapsed: {elapsed:.2f}s")

    def should_process(self) -> bool:
        """Check if accumulation time is complete"""
        if not self.is_building:
            return False

        elapsed = time.time() - self.start_time
        return elapsed >= self.accumulation_time

    def extract_planes(self, pcd: o3d.geometry.PointCloud, max_planes: int = 3) -> Tuple[List[np.ndarray], o3d.geometry.PointCloud]:
        """
        Extract planes using RANSAC

        Args:
            pcd: Input point cloud
            max_planes: Maximum number of planes to extract

        Returns:
            List of plane equations [a, b, c, d] and remaining point cloud
        """
        planes = []
        remaining_pcd = pcd

        for i in range(max_planes):
            if len(remaining_pcd.points) < 100:
                break

            plane_model, inliers = remaining_pcd.segment_plane(
                distance_threshold=self.plane_distance_threshold,
                ransac_n=3,
                num_iterations=1000
            )

            if len(inliers) < 100:
                break

            planes.append(plane_model)
            remaining_pcd = remaining_pcd.select_by_index(inliers, invert=True)
            print(f"[GeometryExtraction] Extracted plane {i+1}: {len(inliers)} inliers")

        return planes, remaining_pcd

    def cluster_and_fit_obb(self, pcd: o3d.geometry.PointCloud) -> List[Dict]:
        """
        Cluster remaining points and fit OBB to each cluster

        Args:
            pcd: Point cloud after plane removal

        Returns:
            List of obstacle dictionaries
        """
        if len(pcd.points) < self.cluster_min_points:
            print("[GeometryExtraction] Not enough points for clustering")
            return []

        # DBSCAN clustering
        labels = np.array(pcd.cluster_dbscan(
            eps=self.cluster_eps,
            min_points=self.cluster_min_points,
            print_progress=False
        ))

        max_label = labels.max()
        print(f"[GeometryExtraction] Found {max_label + 1} clusters")

        obstacles = []

        for i in range(max_label + 1):
            cluster_indices = np.where(labels == i)[0]
            cluster_pcd = pcd.select_by_index(cluster_indices)

            if len(cluster_pcd.points) < self.cluster_min_points:
                continue

            # Compute OBB
            obb = cluster_pcd.get_oriented_bounding_box()

            # Extract OBB parameters
            center = obb.center
            extent = obb.extent

            # Add safety margin
            extent_with_margin = extent + 2 * self.safety_margin

            obstacles.append({
                "name": f"lidar_box_{i}",
                "type": "box",
                "position": center.tolist(),
                "dimensions": extent_with_margin.tolist(),
                "rotation": obb.R.tolist(),
                "color": [0.8, 0.2, 0.2, 0.8]
            })

        return obstacles

    def limit_obstacles(self, obstacles: List[Dict], vehicle_position: np.ndarray = np.array([0, 0, 0])) -> List[Dict]:
        """
        Limit number of obstacles by keeping closest ones

        Args:
            obstacles: List of obstacles
            vehicle_position: Vehicle position for distance calculation

        Returns:
            Limited list of obstacles
        """
        if len(obstacles) <= self.max_obstacles:
            return obstacles

        # Calculate distance from vehicle
        for obs in obstacles:
            pos = np.array(obs["position"])
            obs["_distance"] = np.linalg.norm(pos - vehicle_position)

        # Sort by distance and keep closest
        obstacles.sort(key=lambda x: x["_distance"])
        limited = obstacles[:self.max_obstacles]

        # Remove temporary distance field
        for obs in limited:
            del obs["_distance"]

        print(f"[GeometryExtraction] Limited obstacles from {len(obstacles)} to {len(limited)}")
        return limited

    def process_accumulated_pointcloud(self) -> List[Dict]:
        """
        Process accumulated point clouds and extract obstacles

        Returns:
            List of obstacle dictionaries
        """
        if not self.accumulated_points:
            print("[GeometryExtraction] No points accumulated")
            return []

        print(f"[GeometryExtraction] Processing {len(self.accumulated_points)} frames...")
        start_time = time.time()

        # Merge all frames
        merged_points = np.vstack(self.accumulated_points)
        print(f"[GeometryExtraction] Merged points: {len(merged_points)}")

        # Create Open3D point cloud
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(merged_points)

        # Step 1: Voxel downsampling
        pcd_down = pcd.voxel_down_sample(voxel_size=self.voxel_size)
        print(f"[GeometryExtraction] After downsampling: {len(pcd_down.points)} points")

        # Step 2: Statistical outlier removal
        pcd_filtered, _ = pcd_down.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
        print(f"[GeometryExtraction] After filtering: {len(pcd_filtered.points)} points")

        # Step 3: Extract planes
        planes, pcd_remaining = self.extract_planes(pcd_filtered)
        print(f"[GeometryExtraction] Extracted {len(planes)} planes, remaining: {len(pcd_remaining.points)} points")

        # Step 4: Cluster and fit OBB
        obstacles = self.cluster_and_fit_obb(pcd_remaining)
        print(f"[GeometryExtraction] Extracted {len(obstacles)} obstacles")

        # Step 5: Limit obstacle count
        obstacles = self.limit_obstacles(obstacles)

        elapsed = time.time() - start_time
        print(f"[GeometryExtraction] Processing completed in {elapsed:.2f}s")

        # Reset state
        self.is_building = False
        self.accumulated_points = []

        return obstacles


def main():
    """Main entry point for Dora geometry extraction node"""
    print("=== Geometry Extraction Node ===")

    node = Node()
    extractor = GeometryExtractionNode()

    for event in node:
        event_type = event["type"]

        if event_type == "INPUT":
            input_id = event["id"]

            if input_id == "mapping_start":
                # Start accumulation
                extractor.start_accumulation()

            elif input_id == "vehicle_pointcloud":
                # Accumulate point cloud
                try:
                    points_flat = event["value"].to_numpy()
                    points = points_flat.reshape(-1, 3)
                    extractor.add_pointcloud(points)

                    # Check if accumulation complete
                    if extractor.should_process():
                        print("[GeometryExtraction] Accumulation complete, processing...")
                        obstacles = extractor.process_accumulated_pointcloud()

                        # Send obstacles to planning scene
                        import json
                        obstacles_json = json.dumps(obstacles).encode('utf-8')
                        node.send_output(
                            "obstacles",
                            pa.array(list(obstacles_json), type=pa.uint8())
                        )

                except Exception as e:
                    print(f"[GeometryExtraction] Error: {e}")
                    import traceback
                    traceback.print_exc()

            elif input_id == "mapping_stop":
                # Stop accumulation
                extractor.is_building = False
                extractor.accumulated_points = []
                print("[GeometryExtraction] Stopped accumulation")

        elif event_type == "STOP":
            print("[GeometryExtraction] Node stopping...")
            break


if __name__ == "__main__":
    main()
