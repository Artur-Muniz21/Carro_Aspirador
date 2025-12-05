import numpy as np
import os

class OccupancyGrid:
    def __init__(self, size_m=8.0, resolution=0.05, origin=(-4.0, -4.0), filename="sim/data/map.npy"):
        """
        size_m: tamanho lateral do mapa em metros (mapa quadrado)
        resolution: metros por célula
        origin: posição (x0, y0) do canto inferior esquerdo do mapa no mundo
        """
        self.size_m = size_m
        self.res = resolution
        self.n = int(size_m / resolution)
        self.origin = origin
        self.filename = filename

        # -1 desconhecido, 0 livre, 1 ocupado
        if os.path.exists(self.filename):
            try:
                self.grid = np.load(self.filename)
                if self.grid.shape != (self.n, self.n):
                    self.grid = np.full((self.n, self.n), -1, dtype=np.int8)
            except Exception:
                self.grid = np.full((self.n, self.n), -1, dtype=np.int8)
        else:
            self.grid = np.full((self.n, self.n), -1, dtype=np.int8)

        self.visit_map = np.zeros((self.n, self.n), dtype=np.int32)
    
    
    def in_bounds(self, ix, iy):
        return 0 <= ix < self.n and 0 <= iy < self.n

    def mark_visit(self, x, y):
        ix, iy = self.world_to_cell(x, y)
        if self.in_bounds(ix, iy):
            self.visit_map[iy, ix] += 1  # <- y primeiro, depois x

    def mark_occupied(self, x, y):
        ix, iy = self.world_to_cell(x, y)
        if self.in_bounds(ix, iy):
            self.grid[iy, ix] = 1  # <- y primeiro, depois x

    def mark_free(self, x, y):
        ix, iy = self.world_to_cell(x, y)
        if self.in_bounds(ix, iy) and self.grid[iy, ix] != 1:  # <- y primeiro
            self.grid[iy, ix] = 0

    def update_from_rays(self, robot_pos, robot_yaw, readings, angles, max_range):
        rx, ry, rz = robot_pos
        MAX_FREE_UPDATE = 0.8  # só para marcar células livres
    
        for r, a in zip(readings, angles):
            theta = robot_yaw + a
            dist_max = min(r, MAX_FREE_UPDATE)
            steps = int(dist_max / self.res) + 1
            for s in range(steps):
                dist = (s / steps) * dist_max
                x = rx + dist * np.cos(theta)
                y = ry + dist * np.sin(theta)
                self.mark_free(x, y)
    
            # marca obstáculo apenas se estiver além do corpo do robô
            if r < max_range:  
                ox = rx + r * np.cos(theta)
                oy = ry + r * np.sin(theta)
                self.mark_occupied(ox, oy)





    def world_to_cell(self, x, y):
        iy = int((y - self.origin[1]) / self.res)  # linha
        ix = int((x - self.origin[0]) / self.res)  # coluna
        return iy, ix

    def save(self):
        os.makedirs(os.path.dirname(self.filename), exist_ok=True)
        np.save(self.filename, self.grid)

    def get_free_cells(self):
        return np.argwhere(self.grid == 0)

    def get_occupied_cells(self):
        return np.argwhere(self.grid == 1)