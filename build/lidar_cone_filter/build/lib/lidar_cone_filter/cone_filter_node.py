"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
import numpy as np
import sensor_msgs_py.point_cloud2 as pc2


def bresenham_line(x0, y0, x1, y1):
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    x, y = x0, y0
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    if dx > dy:
        err = dx / 2.0
        while x != x1:
            cells.append((x, y))
            err -= dy
            if err < 0:
                y += sy
                err += dx
            x += sx
    else:
        err = dy / 2.0
        while y != y1:
            cells.append((x, y))
            err -= dx
            if err < 0:
                x += sx
                err += dy
            y += sy
    cells.append((x1, y1))
    return cells


def pointcloud_to_grid(points, grid_size=0.1, z_min=0, z_max=3):
    x_min, y_min = points[:, 0].min(), points[:, 1].min()
    x_max, y_max = points[:, 0].max(), points[:, 1].max()

    grid_w = int((x_max - x_min) / grid_size) + 1
    grid_h = int((y_max - y_min) / grid_size) + 1

    occupancy_grid = np.zeros((grid_w, grid_h))

    for x, y, z in points:
        if z_min <= z <= z_max:
            i = int((x - x_min) / grid_size)
            j = int((y - y_min) / grid_size)
            occupancy_grid[i, j] = 1

    return occupancy_grid, x_min, y_min


def compute_shadow_grid(occupancy_grid, lidar_pos):
    shadow_grid = np.zeros_like(occupancy_grid)
    lidar_i, lidar_j = lidar_pos
    for i, j in np.argwhere(occupancy_grid == 1):
        line_cells = bresenham_line(lidar_i, lidar_j, i, j)
        for ci, cj in line_cells[:-1]:  # excluye la celda ocupada final
            if occupancy_grid[ci, cj] == 0:
                shadow_grid[ci, cj] = 1
    return shadow_grid


def create_cone_mask(occupancy_grid, shadow_grid, lidar_pos, obj_cells, theta_deg=15):
    theta = np.deg2rad(theta_deg)
    mask = np.zeros_like(occupancy_grid)
    lidar_vec = np.array(lidar_pos)

    for obj_i, obj_j in obj_cells:
        vec_obj = np.array([obj_i, obj_j]) - lidar_vec
        for i, j in np.argwhere((occupancy_grid + shadow_grid) > 0):
            vec_cell = np.array([i, j]) - lidar_vec
            dot = np.dot(vec_obj, vec_cell)
            norm_prod = np.linalg.norm(vec_obj) * np.linalg.norm(vec_cell)
            if norm_prod == 0:
                angle = 0
            else:
                angle = np.arccos(np.clip(dot / norm_prod, -1, 1))
            if angle <= theta / 2:
                mask[i, j] = 1
    return mask


class ConeFilterNode(Node):
    def __init__(self):
        super().__init__('cone_filter_node')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/lexus3/os_center/points',
            self.pointcloud_callback,
            10
        )
        self.get_logger().info("Cone filter node started!")
        self.publisher = self.create_publisher(PointCloud2, '/cone_mask', 10)

    def pointcloud_callback(self, msg):
        # Convertir PointCloud2 a numpy array
        self.get_logger().info(f"PointCloud received with {msg.width} x {msg.height} points")

        points = np.array(
            [[x, y, z] for x, y, z in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)]
        )
        if points.shape[0] == 0:
            return

        # Grid occupancy
        grid_size = 0.1
        occupancy_grid, x_min, y_min = pointcloud_to_grid(points, grid_size)

        # Posición lidar en el grid (0,0 de la nube)
        lidar_pos = (int(-x_min / grid_size), int(-y_min / grid_size))

        # Sombras
        shadow_grid = compute_shadow_grid(occupancy_grid, lidar_pos)

        # Cono hacia objetos
        obj_cells = np.argwhere(occupancy_grid == 1)
        cone_mask = create_cone_mask(occupancy_grid, shadow_grid, lidar_pos, obj_cells, theta_deg=20)

        # Publicar la máscara
        self.publish_mask(cone_mask, x_min, y_min, grid_size)

        self.get_logger().info(f"Cone mask generated with {np.sum(cone_mask)} cells occupied")

    def publish_mask(self, cone_mask, x_min, y_min, grid_size):
        points = []
        for i, j in np.argwhere(cone_mask == 1):
            x = x_min + i * grid_size
            y = y_min + j * grid_size
            points.append([x, y, 0])

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'lexus3/os_center_a_laser_data_frame'  # mismo frame que tu nube original
        pc2_msg = pc2.create_cloud_xyz32(header, points)
        self.publisher.publish(pc2_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ConeFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

    """

"""
# Versión solo casillas negras donde hay objetos
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
import sensor_msgs_py.point_cloud2 as pc2

class SimpleGridNode(Node):
    def __init__(self):
        super().__init__('simple_grid_node')
        
        # --- PARÁMETROS ---
        self.m = 50.0      # Tamaño total del mapa (metros)
        self.n = 0.5       # Tamaño de casilla (metros)
        self.width = int(self.m / self.n)
        
        self.sub = self.create_subscription(PointCloud2, '/patchworkpp/nonground', self.callback, 10)
        self.pub = self.create_publisher(OccupancyGrid, '/map_out', 10)
        
        self.get_logger().info(f"Corrigiendo orientación: Grid de {self.m}m con casillas de {self.n}m")

    def callback(self, msg):
        # 1. Matriz inicializada en -1 (Gris/Desconocido)
        # La creamos de tamaño (width, width)
        grid_data = np.full((self.width, self.width), -1, dtype=np.int8)
        
        points = pc2.read_points_numpy(msg, field_names=("x", "y"), skip_nans=True)
        
        # El offset sitúa el sensor (0,0) en el centro de la rejilla
        offset = self.width // 2
        
        for p in points:
            # IMPORTANTE: Usamos floor para que el mapeo sea exacto en negativos
            # gx corresponde al eje X (adelante), gy al eje Y (izquierda)
            gx = int(np.floor(p[0] / self.n)) + offset
            gy = int(np.floor(p[1] / self.n)) + offset
            
            # Verificamos límites
            if 0 <= gx < self.width and 0 <= gy < self.width:
                grid_data[gx, gy] = 100

        # 2. CONSTRUIR EL MENSAJE
        g_msg = OccupancyGrid()
        g_msg.header = msg.header
        g_msg.info.resolution = self.n
        g_msg.info.width = self.width
        g_msg.info.height = self.width
        
        # El origen es la esquina inferior izquierda
        g_msg.info.origin.position.x = -(self.m / 2)
        g_msg.info.origin.position.y = -(self.m / 2)
        g_msg.info.origin.position.z = 0.0

        # 3. TRUCO DE ORIENTACIÓN: 
        # ROS lee [y][x] o [fila][columna] empezando por abajo.
        # Transponemos la matriz para que X e Y de la nube coincidan con el Grid.
        # Luego aplanamos.
        final_data = grid_data.T.flatten(order='C')
        g_msg.data = final_data.tolist()
        
        self.pub.publish(g_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SimpleGridNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()

"""

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
import sensor_msgs_py.point_cloud2 as pc2

class CustomShadowGrid(Node):
    def __init__(self):
        super().__init__('custom_shadow_grid')
        
        # --- PARÁMETROS ---
        self.m = 50.0      # Tamaño total del mapa (metros)
        self.n = 0.5       # Tamaño de casilla (metros)
        self.width = int(self.m / self.n)
        
        self.sub = self.create_subscription(PointCloud2, '/patchworkpp/nonground', self.callback, 10)
        self.pub = self.create_publisher(OccupancyGrid, '/map_out', 10)
        
        self.get_logger().info("Configurando sombras personalizadas...")

    def callback(self, msg):
        # 1. Inicializar todo como SOMBRA
        # Usamos un valor que RViz identifique como color (si usas Costmap será azulado)
        # Por defecto, el valor -1 es el que mejor se separa visualmente.
        grid_data = np.full((self.width, self.width), -1, dtype=np.int8)
        
        points = pc2.read_points_numpy(msg, field_names=("x", "y"), skip_nans=True)
        offset = self.width // 2
        cx, cy = offset, offset

        # 2. Celdas ocupadas únicas
        indices = ((points / self.n) + offset).astype(int)
        mask = (indices[:, 0] >= 0) & (indices[:, 0] < self.width) & \
               (indices[:, 1] >= 0) & (indices[:, 1] < self.width)
        unique_cells = np.unique(indices[mask], axis=0)

        # 3. Ray Casting
        for cell in unique_cells:
            gx, gy = int(cell[0]), int(cell[1])
            # Pintamos de BLANCO (0) el camino visible
            self.trazar_rayo(grid_data, cx, cy, gx, gy)
            # Pintamos de NEGRO (100) el obstáculo
            grid_data[gx, gy] = 100

        # 4. Mensaje y transposición para orientación correcta
        g_msg = OccupancyGrid()
        g_msg.header = msg.header
        g_msg.info.resolution = self.n
        g_msg.info.width = self.width
        g_msg.info.height = self.width
        g_msg.info.origin.position.x = -(self.m / 2)
        g_msg.info.origin.position.y = -(self.m / 2)

        # Transponer para alinear ejes X-Y
        final_data = grid_data.T.flatten(order='C')
        g_msg.data = final_data.tolist()
        
        self.pub.publish(g_msg)

    def trazar_rayo(self, grid, x0, y0, x1, y1):
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        while (x0, y0) != (x1, y1):
            if 0 <= x0 < self.width and 0 <= y0 < self.width:
                grid[x0, y0] = 0 # Blanco
            e2 = 2 * err
            if e2 > -dy: err -= dy; x0 += sx
            if e2 < dx: err += dx; y0 += sy

def main(args=None):
    rclpy.init(args=args)
    node = CustomShadowGrid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()

