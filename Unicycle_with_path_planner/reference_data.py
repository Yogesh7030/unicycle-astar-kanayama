import numpy as np
import math

def headings_along_cells(dense_cells):
    if len(dense_cells) == 0:
        return []
    if len(dense_cells) == 1:
        return [0.0]

    thetas = []
    for (x0,y0),(x1,y1) in zip(dense_cells, dense_cells[1:]):
        thetas.append(math.atan2(y1 - y0, x1 - x0))
    thetas.append(thetas[-1])  # repeat last
    return thetas

def unwrap_angles(thetas):
    un = np.unwrap(np.array(thetas))
    return un.tolist()

def curvature_along_cells(dense_cells, eps=1e-6):
    n = len(dense_cells)
    if n < 3:
        return [0.0]*n
    kappa = [0.0]*n
    for i in range(1, n-1):
        x0,y0 = dense_cells[i-1]
        x1,y1 = dense_cells[i]
        x2,y2 = dense_cells[i+1]
        ax, ay = x1 - x0, y1 - y0          # vector A = p1 - p0
        bx, by = x2 - x1, y2 - y1          # vector B = p2 - p1
        cx, cy = x2 - x0, y2 - y0          # vector C = p2 - p0
        area2 = ax*cy - ay*cx              # 2 * signed triangle area (A × C)_z
        la = math.hypot(ax, ay)            # |A|
        lb = math.hypot(bx, by)            # |B|
        lc = math.hypot(cx, cy)            # |C|
        denominator = max(la*lb*lc, eps)
        kappa[i] = 2.0 * area2 / denominator     # discrete signed curvature
    kappa[0] = kappa[1]
    kappa[-1] = kappa[-2]
    return kappa

def speed_from_curvature(kappa, v_max, a_lat_max, a_max, Ts, v_min=0.05, eps=1e-6):
    n = len(kappa)
    v_curve = [min(v_max, math.sqrt(a_lat_max / (abs(k)+eps))) for k in kappa]
    first_value = max(v_min, min(v_max, v_curve[0]))
    v = [first_value]
    for i in range(1, n):
        v_allowed = v[i-1] + a_max*Ts
        v.append(max(v_min, min(v_curve[i], v_max, v_allowed)))
    for i in range(n-2, -1, -1):
        v_allowed = v[i+1] + a_max*Ts
        v[i] = min(v[i], v_allowed)
        v[i] = max(v_min, min(v[i], v_max))
    return v

def omega_from_v_kappa(v, kappa):
    return [vi*ki for vi,ki in zip(v, kappa)]

def cell_to_world_bottom_left(cx, cy, res, height, origin=(0.0, 0.0)):
    ox, oy = origin
    x = ox + (cx + 0.5) * res
    y_math = (height - 1 - cy) + 0.5
    y = oy + y_math * res
    return (x, y)