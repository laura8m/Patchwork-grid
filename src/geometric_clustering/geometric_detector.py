import open3d as o3d
import numpy as np
import sys
import os
import argparse
import time
import csv
from scipy.spatial.transform import Rotation as R

# Optional ROS imports
try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import PointCloud2, PointField
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point
    from std_msgs.msg import Header, ColorRGBA
    import struct
    HAS_ROS = True
except ImportError:
    HAS_ROS = False
    print("ROS 2 python libraries not found. RViz visualization disabled.")

# Optional Patchwork import
try:
    import pypatchworkpp
    HAS_PATCHWORK = True
except ImportError:
    HAS_PATCHWORK = False
    print("pypatchworkpp not found. Patchwork segmentation disabled.")

def create_point_cloud2(points, colors, frame_id="velodyne"):
    """
    Creates a sensor_msgs/PointCloud2 message from numpy arrays.
    """
    if not HAS_ROS: return None
    
    msg = PointCloud2()
    msg.header = Header()
    msg.header.frame_id = frame_id
    msg.header.stamp = rclpy.clock.Clock().now().to_msg()
    msg.height = 1
    msg.width = points.shape[0]
    
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = msg.point_step * points.shape[0]
    msg.is_dense = True
    
    r = (colors[:, 0] * 255).astype(np.uint32)
    g = (colors[:, 1] * 255).astype(np.uint32)
    b = (colors[:, 2] * 255).astype(np.uint32)
    rgb = np.left_shift(r, 16) | np.left_shift(g, 8) | b
    rgb_float = list(struct.unpack(f'{len(rgb)}f', struct.pack(f'{len(rgb)}I', *rgb)))
    
    buffer = []
    for i in range(points.shape[0]):
        buffer.append(struct.pack('ffff', points[i,0], points[i,1], points[i,2], rgb_float[i]))
    
    msg.data = b"".join(buffer)
    return msg

class SegmenterStrategy:
    def segment(self, pcd):
        """Returns (ground_pcd, objects_pcd)"""
        raise NotImplementedError

class Open3DSegmenter(SegmenterStrategy):
    def segment(self, pcd):
        plane_model, inliers = pcd.segment_plane(distance_threshold=0.2, ransac_n=3, num_iterations=1000)
        return pcd.select_by_index(inliers), pcd.select_by_index(inliers, invert=True)

class CustomSegmenter(SegmenterStrategy):
    def segment(self, pcd):
        points = np.asarray(pcd.points)
        mask = points[:, 2] < -1.5 
        inliers = np.where(mask)[0]
        return pcd.select_by_index(inliers), pcd.select_by_index(inliers, invert=True)

class PatchworkSegmenter(SegmenterStrategy):
    def __init__(self):
        try:
            import pypatchworkpp
            self.has_patchwork = True
        except ImportError:
            self.has_patchwork = False
            raise ImportError("Patchwork++ not installed")
            
        params = pypatchworkpp.Parameters()
        params.verbose = False
        self.patchwork = pypatchworkpp.patchworkpp(params)

    def segment(self, pcd):
        points = np.asarray(pcd.points)
        if points.shape[1] == 3:
            points = np.hstack((points, np.zeros((points.shape[0], 1))))
        points = np.ascontiguousarray(points, dtype=np.float32)
        
        self.patchwork.estimateGround(points)
        ground_pts = self.patchwork.getGround()
        nonground_pts = self.patchwork.getNonground()
        
        ground_pcd = o3d.geometry.PointCloud()
        ground_pcd.points = o3d.utility.Vector3dVector(ground_pts[:, :3])
        objects_pcd = o3d.geometry.PointCloud()
        objects_pcd.points = o3d.utility.Vector3dVector(nonground_pts[:, :3])
        
        return ground_pcd, objects_pcd

class GeometricAnalyzer:
    def __init__(self):
        pass

    def analyze(self, cluster_pcd, cluster_id):
        if len(cluster_pcd.points) < 4:
            return None, None

        # 1. Convex Hull
        hull, _ = cluster_pcd.compute_convex_hull()
        
        # 2. Oriented Bounding Box (PCA internally)
        obb = cluster_pcd.get_oriented_bounding_box()
        obb.color = (0, 1, 0)
        hull.paint_uniform_color((1, 0, 0))

        # 3. Extract Metrics
        center = obb.center
        extent = obb.extent
        rot_matrix = obb.R
        
        r = R.from_matrix(rot_matrix.copy())
        euler = r.as_euler('xyz', degrees=True)

        metrics = {
            'id': cluster_id,
            'cx': center[0], 'cy': center[1], 'cz': center[2],
            'dx': extent[0], 'dy': extent[1], 'dz': extent[2],
            'roll': euler[0], 'pitch': euler[1], 'yaw': euler[2],
            'volume': obb.volume()
        }
        
        return metrics, {'obb': obb, 'hull': hull}

class LidarProcessor(Node if HAS_ROS else object):
    def __init__(self, file_path, seg_method="open3d", viz_mode="both", output_csv="objects_data.csv"):
        if HAS_ROS:
            super().__init__('geometric_lidar_processor')
            # Renamed to viz_publishers to avoid conflict with Node.publishers
            self.viz_publishers = {}
            self.marker_publishers = {}
        
        self.file_path = file_path
        self.viz_mode = viz_mode
        self.output_csv = output_csv
        self.pcd = self.load_point_cloud(file_path)
        
        self.analyzer = GeometricAnalyzer()

        self.methods = []
        if seg_method == "all":
            self.methods = ["open3d", "patchwork"]
        else:
            self.methods = [seg_method]
            
        self.segmenters = {}
        for m in self.methods:
            if m == "open3d":
                self.segmenters[m] = Open3DSegmenter()
            elif m == "patchwork":
                self.segmenters[m] = PatchworkSegmenter()
            elif m == "custom":
                self.segmenters[m] = CustomSegmenter()
            
            if HAS_ROS:
                self.viz_publishers[f"{m}_objects"] = self.create_publisher(PointCloud2, f'{m}/clustered_objects', 10)
                self.viz_publishers[f"{m}_ground"] = self.create_publisher(PointCloud2, f'{m}/ground_cloud', 10)
                self.marker_publishers[f"{m}_markers"] = self.create_publisher(MarkerArray, f'{m}/markers', 10)

    def load_point_cloud(self, file_path):
        print(f"Loading {file_path}...")
        ext = os.path.splitext(file_path)[1]
        try:
            if ext == ".bin":
                scan = np.fromfile(file_path, dtype=np.float32).reshape((-1, 4))
                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(scan[:, :3])
                return pcd
            else:
                return o3d.io.read_point_cloud(file_path)
        except Exception as e:
            print(f"Failed to load: {e}")
            return None

    def create_marker_array(self, analysis_results, method_name):
        if not HAS_ROS: return None
        marker_array = MarkerArray()
        
        for i, res in enumerate(analysis_results):
            metrics = res['metrics']
            viz = res['viz']
            obb = viz['obb']
            
            marker = Marker()
            marker.header.frame_id = "velodyne"
            marker.header.stamp = rclpy.clock.Clock().now().to_msg()
            marker.ns = f"{method_name}_bbox"
            marker.id = metrics['id']
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = metrics['cx']
            marker.pose.position.y = metrics['cy']
            marker.pose.position.z = metrics['cz']
            
            q = R.from_matrix(obb.R.copy()).as_quat()
            marker.pose.orientation.x = q[0]
            marker.pose.orientation.y = q[1]
            marker.pose.orientation.z = q[2]
            marker.pose.orientation.w = q[3]
            
            marker.scale.x = metrics['dx']
            marker.scale.y = metrics['dy']
            marker.scale.z = metrics['dz']
            
            marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.3)
            marker.lifetime = rclpy.duration.Duration(seconds=1.5).to_msg()
            marker_array.markers.append(marker)
            
            text_marker = Marker()
            text_marker.header = marker.header
            text_marker.ns = f"{method_name}_text"
            text_marker.id = metrics['id']
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = metrics['cx']
            text_marker.pose.position.y = metrics['cy']
            text_marker.pose.position.z = metrics['cz'] + metrics['dz']/2 + 0.5
            text_marker.scale.z = 0.5
            text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text_marker.text = f"ID:{metrics['id']}"
            text_marker.lifetime = marker.lifetime
            marker_array.markers.append(text_marker)
            
            # --- Hull Marker (Line List) ---
            hull = viz.get('hull')
            if hull and hasattr(hull, 'triangles') and hasattr(hull, 'vertices'):
                hull_marker = Marker()
                hull_marker.header = marker.header
                hull_marker.ns = f"{method_name}_hull"
                hull_marker.id = metrics['id']
                hull_marker.type = Marker.LINE_LIST
                hull_marker.action = Marker.ADD
                hull_marker.pose.orientation.w = 1.0
                hull_marker.scale.x = 0.05 # Line width
                hull_marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.8) # Red wireframe
                hull_marker.lifetime = marker.lifetime
                
                vertices = np.asarray(hull.vertices)
                triangles = np.asarray(hull.triangles)
                
                for tri in triangles:
                    # Line 1: v0 -> v1
                    p0 = Point(x=vertices[tri[0]][0], y=vertices[tri[0]][1], z=vertices[tri[0]][2])
                    p1 = Point(x=vertices[tri[1]][0], y=vertices[tri[1]][1], z=vertices[tri[1]][2])
                    p2 = Point(x=vertices[tri[2]][0], y=vertices[tri[2]][1], z=vertices[tri[2]][2])
                    
                    hull_marker.points.append(p0)
                    hull_marker.points.append(p1)
                    
                    hull_marker.points.append(p1)
                    hull_marker.points.append(p2)
                    
                    hull_marker.points.append(p2)
                    hull_marker.points.append(p0)
                    
                marker_array.markers.append(hull_marker)
            
        return marker_array

    def save_to_csv(self, all_metrics, filename):
        if not all_metrics: return
        keys = all_metrics[0].keys()
        with open(filename, 'w', newline='') as output_file:
            dict_writer = csv.DictWriter(output_file, keys)
            dict_writer.writeheader()
            dict_writer.writerows(all_metrics)
        print(f"Saved {len(all_metrics)} objects to {filename}")

    def run(self):
        if self.pcd is None: return

        first_method_geometries = [] 

        for method_name, segmenter in self.segmenters.items():
            print(f"--- Processing with {method_name} ---")
            
            start = time.time()
            ground_pcd, objects_pcd = segmenter.segment(self.pcd)
            
            with o3d.utility.VerbosityContextManager(o3d.utility.VerbosityLevel.Debug) as cm:
                labels = np.array(objects_pcd.cluster_dbscan(eps=0.5, min_points=10, print_progress=False))
            max_label = labels.max()
            
            print(f"[{method_name}] Found {max_label + 1} clusters. Analyzing geometry...")
            
            analysis_results = []
            collected_metrics_for_csv = []
            
            import matplotlib.pyplot as plt
            cmap = plt.get_cmap("tab20")
            colors = cmap(labels / (max_label if max_label > 0 else 1))
            colors[labels < 0] = 0
            objects_pcd.colors = o3d.utility.Vector3dVector(colors[:, :3])
            ground_pcd.paint_uniform_color([0.5, 0.5, 0.5])
            
            geometries_for_viz = [ground_pcd, objects_pcd]

            for i in range(max_label + 1):
                img_indices = np.where(labels == i)[0]
                cluster_pcd = objects_pcd.select_by_index(img_indices)
                
                metrics, viz_data = self.analyzer.analyze(cluster_pcd, i)
                if metrics:
                    analysis_results.append({'metrics': metrics, 'viz': viz_data})
                    collected_metrics_for_csv.append(metrics)
                    geometries_for_viz.append(viz_data['obb'])
            
            self.save_to_csv(collected_metrics_for_csv, f"{method_name}_{self.output_csv}")

            if not first_method_geometries:
                first_method_geometries = geometries_for_viz

            if HAS_ROS and (self.viz_mode == "rviz" or self.viz_mode == "both"):
                obj_msg = create_point_cloud2(np.asarray(objects_pcd.points), np.asarray(objects_pcd.colors))
                ground_msg = create_point_cloud2(np.asarray(ground_pcd.points), np.asarray(ground_pcd.colors))
                marker_array = self.create_marker_array(analysis_results, method_name)
                
                if not hasattr(self, 'cached_msgs'):
                    self.cached_msgs = []
                
                if obj_msg: 
                    self.viz_publishers[f"{method_name}_objects"].publish(obj_msg)
                    self.cached_msgs.append((self.viz_publishers[f"{method_name}_objects"], obj_msg))
                    
                if ground_msg: 
                    self.viz_publishers[f"{method_name}_ground"].publish(ground_msg)
                    self.cached_msgs.append((self.viz_publishers[f"{method_name}_ground"], ground_msg))
                    
                if marker_array:
                    self.marker_publishers[f"{method_name}_markers"].publish(marker_array)
                    self.cached_msgs.append((self.marker_publishers[f"{method_name}_markers"], marker_array))

        if self.viz_mode == "open3d" or self.viz_mode == "both":    
            print(f"Opening Open3D window (Showing {self.methods[0]} results)...")
            o3d.visualization.draw_geometries(first_method_geometries, window_name=f"Geometric Detection ({self.methods[0]})")
        
        if self.viz_mode == "rviz" and HAS_ROS:
             print("Keep alive for ROS publishing... (Ctrl+C to exit)")
             try:
                 while rclpy.ok():
                    if hasattr(self, 'cached_msgs'):
                        for pub, msg in self.cached_msgs:
                            pub.publish(msg)
                    rclpy.spin_once(self, timeout_sec=1.0)
             except KeyboardInterrupt:
                 pass

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file", help="Path to .bin or .pcd file", nargs='?', default="/home/insia/lidar_ws/src/patchwork-plusplus/data/000000.bin")
    parser.add_argument("--seg", choices=["open3d", "patchwork", "custom", "all"], default="open3d", help="Ground segmentation method")
    parser.add_argument("--viz", choices=["open3d", "rviz", "both"], default="both", help="Visualization mode")
    args = parser.parse_args()

    if HAS_ROS:
        rclpy.init()

    try:
        processor = LidarProcessor(args.file, args.seg, args.viz)
        processor.run()
    finally:
        if HAS_ROS and rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
