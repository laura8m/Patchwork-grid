# Separation of Geometric Markers Plan

## Goal
Allow independent toggling of Bounding Boxes/Hulls for Open3D and Patchwork in RViz.

## Proposed Changes

### 1. [src/geometric_clustering/geometric_detector.py](file:///home/insia/lidar_ws/src/geometric_clustering/geometric_detector.py)
*   **Current**: Single global publisher `self.marker_pub` on `/geometric_markers`.
*   **New**: Dictionary of publishers `self.marker_publishers` (e.g., `{'open3d': Pub('/open3d/markers'), ...}`).
*   **Logic**: In the main loop, publish the `MarkerArray` to the specific publisher for that method.

### 2. [src/geometric_clustering/geometric.rviz](file:///home/insia/lidar_ws/src/geometric_clustering/geometric.rviz)
*   Remove the global "Bounding Boxes" display.
*   Add a `MarkerArray` display inside the **Open3D (Reference)** group:
    *   Topic: `/open3d/markers`
    *   Name: `Geometric Info`
*   Add a `MarkerArray` display inside the **Patchwork++** group:
    *   Topic: `/patchwork/markers`
    *   Name: `Geometric Info`

## Verification
1.  Launch detector and RViz.
2.  Toggle the "Open3D" group -> Points AND Boxes/Hulls should disappear/appear together.
3.  Toggle the "Patchwork" group -> Points AND Boxes/Hulls should disappear/appear together.
