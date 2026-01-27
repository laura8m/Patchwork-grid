import open3d as o3d
import numpy as np
import sys
import os
import matplotlib.pyplot as plt

def load_point_cloud(file_path):
    print(f"Loading {file_path}...")
    ext = os.path.splitext(file_path)[1]
    if ext == ".bin":
        # Assumes KITTI format (x, y, z, intensity)
        try:
            scan = np.fromfile(file_path, dtype=np.float32)
            scan = scan.reshape((-1, 4))
            points = scan[:, :3]
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points)
            return pcd
        except Exception as e:
            print(f"Error loading .bin file: {e}")
            return None
    elif ext == ".pcd" or ext == ".ply":
        try:
            pcd = o3d.io.read_point_cloud(file_path)
            return pcd
        except Exception as e:
            print(f"Error loading point cloud: {e}")
            return None
    else:
        print(f"Unsupported format: {ext}")
        return None

def main():
    if len(sys.argv) > 1:
        file_path = sys.argv[1]
    else:
        # Default to the sample found in patchwork-plusplus
        file_path = "/home/insia/lidar_ws/src/patchwork-plusplus/data/000000.bin"
    
    if not os.path.exists(file_path):
        print(f"File not found: {file_path}")
        print("Please provide a path to a .pcd or .bin file as an argument.")
        return

    pcd = load_point_cloud(file_path)
    if pcd is None or len(pcd.points) == 0:
        print("Point cloud is empty or failed to load.")
        return

    print(f"Loaded {len(pcd.points)} points.")

    # 1. Ground Segmentation
    print("Step A: Segmenting ground (Open3D segment_plane)...")
    # Adjust parameters as needed. 
    # distance_threshold: Max distance a point can be from the plane model, and still be considered an inlier.
    # ransac_n: Number of points to sample to estimate a plane.
    # num_iterations: How often to sample the plane.
    plane_model, inliers = pcd.segment_plane(distance_threshold=0.2, ransac_n=3, num_iterations=1000)
    
    # Extract inliers (ground) and outliers (objects)
    ground_pcd = pcd.select_by_index(inliers)
    objects_pcd = pcd.select_by_index(inliers, invert=True)
    
    ground_pcd.paint_uniform_color([0.5, 0.5, 0.5]) # Grey ground
    # We will color objects by cluster later

    print(f"Ground points: {len(ground_pcd.points)}")
    print(f"Object/Non-ground points: {len(objects_pcd.points)}")

    # 2. Clustering (DBSCAN)
    print("Step B: Clustering objects (DBSCAN)...")
    # eps: Density parameter that is used to find neighboring points.
    # min_points: Minimum number of points to form a cluster.
    with o3d.utility.VerbosityContextManager(o3d.utility.VerbosityLevel.Debug) as cm:
        labels = np.array(objects_pcd.cluster_dbscan(eps=0.5, min_points=10, print_progress=True))

    max_label = labels.max()
    print(f"Point cloud has {max_label + 1} clusters")
    
    # Colorize clusters
    # Use matplotlib's tab20 colormap
    colors = plt.get_cmap("tab20")(labels / (max_label if max_label > 0 else 1))
    colors[labels < 0] = 0  # Noise is black
    objects_pcd.colors = o3d.utility.Vector3dVector(colors[:, :3])

    # 3. Visualization
    print("Visualizing... (Close window to exit)")
    # We draw both the ground and the clustered objects
    o3d.visualization.draw_geometries([ground_pcd, objects_pcd], 
                                      window_name="Ground Segmentation & Clustering",
                                      width=1024, height=768,
                                      left=50, top=50)

if __name__ == "__main__":
    main()
