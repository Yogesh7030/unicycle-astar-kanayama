import numpy as np
from scipy.ndimage import binary_dilation
import math

class Grid:
    def __init__(self):
        self.height = 150
        self.width = 150
        self.robot_radius = 0.2
        self.res = 0.05

        self.grid = -1 * np.ones((self.height, self.width), dtype=np.int8)
        self.rng = np.random.default_rng(42)
        self.obstacle()
        self.grid[self.height - 5: self.height, 0:5] = 0
        self.grid[0:5, self.width - 5: self.width] = 0

        self.inflated_grid = self.inflate_grid()


    def obstacle(self):
        for _ in range(50):
            x_coordinate = self.rng.integers(0, self.width)
            y_coordinate = self.rng.integers(0, self.height)
            self.grid[y_coordinate, x_coordinate] = 1

    def inflate_grid(self):
        cell_size = int(math.ceil(self.robot_radius / self.res))
        if cell_size <= 0:
            return self.grid.copy()
        ys, xs = np.ogrid[-cell_size:cell_size + 1, -cell_size:cell_size + 1]
        filter_circle = (xs * xs + ys * ys) <= cell_size * cell_size
        obstacles = (self.grid == 1)
        inflated = binary_dilation(obstacles, structure=filter_circle)

        new_grid = self.grid.copy()
        new_grid[inflated] = 1
        return new_grid

