import math
import heapq

class PathPlanner:
    def __init__(self):
        self.allow_unknown = True
        self.unknown_penalty = 0.3

    def a_star(self, raw_grid, new_grid, start_node, goal_node):

        height, width = raw_grid.shape
        sx, sy = start_node
        gx, gy = goal_node

        def inb(x_cord, y_cord):
            return (0 <= x_cord < width) and (0 <= y_cord < height)

        if not inb(sx, sy) or not inb(gx, gy):
            return []
        if (sx, sy) == (gx, gy):
            return [(sx, sy)]
        if new_grid[sy, sx] == 1 or new_grid[gy, gx] == 1:
            return []

        neighbors = [(+1, 0), (-1, 0), (0, +1), (0, -1),
                     (+1, +1), (+1, -1), (-1, +1), (-1, -1)]

        def heuristic(x_cord, y_cord):
            d_x = abs(x_cord - gx)
            d_y = abs(y_cord - gy)
            h = (d_x + d_y) + (math.sqrt(2) - 2.0) * min(d_x, d_y)
            return h + 1e-6 * d_x

        def corner_blocked(x_cord, y_cord, d_x, d_y):
            if d_x == 0 or d_y == 0:
                return False
            if new_grid[y_cord, x_cord + d_x] == 1:
                return True
            if new_grid[y_cord + d_y, x_cord] == 1:
                return True
            return False

        def step_cost(x_cord, y_cord, n_x, n_y):
            diagonal = (n_x - x_cord != 0) and (n_y - y_cord != 0)
            base = math.sqrt(2.0) if diagonal else 1.0
            penalty = self.unknown_penalty if (raw_grid[n_y, n_x] == -1 and self.allow_unknown) else 0.0
            return base + penalty

        open_heap = []
        heapq.heappush(open_heap, (heuristic(sx, sy), 0.0, sx, sy))
        g_score = {
            (sx, sy): 0.0
        }
        parent = {(sx, sy): None}

        visited = set()

        while open_heap:
            f, g, x, y = heapq.heappop(open_heap)
            if (x, y) in visited:
                continue
            visited.add((x, y))

            if (x, y) == (gx, gy):
                path = []
                current = (x, y)
                while current is not None:
                    path.append(current)
                    current = parent[current]
                path.reverse()
                return path

            for dx, dy in neighbors:
                nx, ny = x + dx, y + dy
                if not inb(nx, ny):
                    continue

                if new_grid[ny, nx] == 1:
                    continue

                # Exploratory policy
                cell_val = raw_grid[ny, nx]
                if (not self.allow_unknown) and (cell_val == -1):
                    continue
                if dx != 0 and dy != 0 and corner_blocked(x, y, dx, dy):
                        continue

                tentative_g = g + step_cost(x, y, nx, ny)

                if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                    g_score[(nx, ny)] = tentative_g
                    parent[(nx, ny)] = (x, y)
                    f_score = tentative_g + heuristic(nx, ny)
                    heapq.heappush(open_heap, (f_score, tentative_g, nx, ny))

        return []

    @staticmethod
    def prune_collinear(path_cells):
        if len(path_cells) <= 2:
            return path_cells[:]
        pruned = [path_cells[0]]
        for i in range(1, len(path_cells) - 1):
            x0, y0 = pruned[-1]
            x1, y1 = path_cells[i]
            x2, y2 = path_cells[i + 1]
            if (x1 - x0) * (y2 - y0) != (y1 - y0) * (x2 - x0):
                pruned.append((x1, y1))
        pruned.append(path_cells[-1])
        return pruned

    @staticmethod
    def bresenham(x0, y0, x1, y1):
        points = []
        dx = abs(x1 - x0)
        sx = 1 if x0 < x1 else -1
        dy = -abs(y1 - y0)
        sy = 1 if y0 < y1 else -1
        error = dx + dy

        while True:
            points.append((x0, y0))
            e2 = 2 * error
            if x0 == x1 and y0 == y1:
                break
            if e2 >= dy:
                error += dy
                x0 = x0 + sx
            if e2 <= dx:
                error += dx
                y0 = y0 + sy
        return points

    def densify_bresenham(self,waypoints):
        if not waypoints:
            return []
        if len(waypoints) == 1:
            return [waypoints[0]]

        dense = []
        for a, b in zip(waypoints, waypoints[1:]):
            seg = self.bresenham(a[0], a[1], b[0], b[1])
            if dense:
                seg = seg[1:]
            dense.extend(seg)
        return dense
