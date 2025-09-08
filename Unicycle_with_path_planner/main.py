import numpy as np
import math
import matplotlib.pyplot as plt
from reference_data import (headings_along_cells,
                            unwrap_angles, curvature_along_cells,
                            speed_from_curvature, omega_from_v_kappa,
                            cell_to_world_bottom_left)
from grid import Grid
from unicycle import Unicycle
from path_planner_algorithm import PathPlanner
from controller_kanayama import KanayamaController
from state_estimator import UnicycleEKF


dt = 0.1
v_max = 0.7
a_lat_max = 1.5
a_max = 0.5
POS_TOL       = 0.10
YAW_TOL       = 5.0 * math.pi/180.0
SETTLE_STEPS  = 6
MAX_IDX_HOP   = 10
NEAR_END_N    = 6
STALL_WINDOW  = 40
PROGRESS_MIN  = 3

grid = Grid()
start = (2, grid.height -3)
goal = (grid.width-3, 2)
global_planner = PathPlanner()

unicycle = Unicycle()

path = global_planner.a_star(
        raw_grid=grid.grid,
        new_grid=grid.inflated_grid,
        start_node=start,
        goal_node=goal,
    )

if not path:
    path_pruned = []
    print("No path found.")
else:
    path_pruned = global_planner.prune_collinear(path)

dense_waypoints = global_planner.densify_bresenham(waypoints=path_pruned)


dense_points_m = [cell_to_world_bottom_left(cx, cy, res = 0.05, height = grid.height)
                  for (cx, cy) in dense_waypoints]
thetas = unwrap_angles(headings_along_cells(dense_points_m))
kappa  = curvature_along_cells(dense_points_m)
v_ref = speed_from_curvature(kappa, v_max, a_lat_max, a_max, dt)
w_ref = omega_from_v_kappa(v_ref, kappa)

state = np.array([dense_points_m[0][0], dense_points_m[0][1], thetas[0]], dtype=float)
P     = np.diag([0.05**2, 0.05**2, (5.0*math.pi/180.0)**2])
Q_u   = np.diag([0.05**2, (2.0*math.pi/180.0)**2])


ekf = UnicycleEKF(x0=state, P0=P, Q_u=Q_u)

ref_xy   = np.array(dense_points_m, dtype=float)
ref_th   = np.array(thetas, dtype=float)
ref_v    = np.array(v_ref, dtype=float)
ref_w    = np.array(w_ref, dtype=float)

seg = np.linalg.norm(np.diff(ref_xy, axis=0), axis=1)
s_cum = np.concatenate([[0.0], np.cumsum(seg)])
xg, yg = ref_xy[-1]
thg    = ref_th[-1]

controller = KanayamaController(
    ref_xy=ref_xy, ref_th=ref_th, ref_v=ref_v, ref_w=ref_w, s_cum=s_cum,
    xg=float(xg), yg=float(yg), thg=float(thg)
)

unicycle.x, unicycle.y, unicycle.th = state.tolist()

idx    = controller.find_nearest_index(float(state[0]), float(state[1]))
settle_count = 0
idx_hist = [idx]
stall_boost = 0
traj = []

for step in range(5000):
    s_rem = float(s_cum[-1] - s_cum[idx])

    v_lim_eff = v_max if s_rem >= 0.50 else min(v_max, 0.25)
    lookahead_eff = min(0.30, max(0.12, s_rem))

    idx_hist.append(idx)
    if len(idx_hist) > STALL_WINDOW:
        idx_hist.pop(0)
        progress = idx_hist[-1] - idx_hist[0]
        if progress < PROGRESS_MIN and stall_boost == 0:
            stall_boost = 15  #tighten for 1.5 s (15 cycles)

    ky_eff  = 2.4
    kth_eff = 1.6
    if stall_boost > 0:
        lookahead_eff = max(0.12, 0.7*lookahead_eff)
        ky_eff  = 3.0
        kth_eff = 1.8
        stall_boost -= 1

    v_cmd, w_cmd, idx_used = controller.compute(
        state_ekf=state, ref_idx=idx,
        kx=1.2, ky=ky_eff, kth=kth_eff,
        v_lim=v_lim_eff, w_lim=2.5,
        lookahead_dist=lookahead_eff,
        l_min=0.10, goal_radius=0.40, turn_boost_min=0.15
    )

    unicycle.model(v_cmd, w_cmd, dt)
    state, P = ekf.predict(v_cmd, w_cmd, dt)

    idx_near = controller.find_nearest_index(state[0], state[1])
    idx = max(idx, idx_near)

    traj.append((state.copy(), v_cmd, w_cmd, idx))

    pos_err = math.hypot(state[0] - xg, state[1] - yg)
    yaw_err = ekf.angle_wrap(thg - state[2])
    near_end = (idx >= len(ref_xy) - NEAR_END_N)

    if near_end and (pos_err < POS_TOL) and (abs(yaw_err) < YAW_TOL):
        settle_count += 1
    else:
        settle_count = 0

    if settle_count >= SETTLE_STEPS:
        unicycle.model(0.0, 0.0, dt)
        print("Parked at goal.")
        time_to_goal = len(traj) * dt
        print(f"Time to goal (sim): {time_to_goal:.2f} s")
        break


traj_states  = np.array([t[0] for t in traj])
res = grid.res
H, W   = grid.height, grid.width
x_max = float(W) * res
y_max = float(H) * res
extent = (0.0, x_max, 0.0, y_max)
obs_raw     = (grid.grid == 1)
obs_inflate = (grid.inflated_grid == 1)
unknown     = (grid.grid == -1)

H, W = grid.height, grid.width

bg_rgb = np.ones((H, W, 3), dtype=float)
bg_rgb[unknown] = np.array([0.92, 0.94, 0.96])   # light gray
bg_rgb[obs_raw] = np.array([0.12, 0.12, 0.12])   # near-black

fig, ax = plt.subplots(figsize=(7.5, 7.5))

ax.imshow(bg_rgb, origin='lower', extent=extent, interpolation='nearest')
ax.imshow(obs_inflate, origin='lower', extent=extent, cmap='Reds', alpha=0.28)

c_ref   = '#2563eb'   # blue-600
c_trk   = '#f59e0b'   # amber-500
c_start = '#22c55e'   # green-500
c_goal  = '#ef4444'   # red-500

# Paths
ax.plot(ref_xy[:,0], ref_xy[:,1], color=c_ref, lw=2.0, alpha=0.9, label='Reference path')
if traj_states.size > 0:
    ax.plot(traj_states[:,0], traj_states[:,1], color=c_trk, lw=2.6, alpha=0.95, label='Tracked trajectory')

# Start & goal markers
ax.scatter(ref_xy[0,0], ref_xy[0,1], s=55, color=c_start, edgecolors='white', linewidths=0.9, zorder=5, label='Start')
ax.scatter(xg, yg, s=85, marker='X', color=c_goal, edgecolors='white', linewidths=1.0, zorder=6, label='Goal')

# Cosmetics
ax.set_aspect('equal', adjustable='box')
ax.set_xlabel('x [m]', fontsize=11)
ax.set_ylabel('y [m]', fontsize=11)
ax.set_title('Path tracking with inflated obstacles', fontsize=13, pad=10)
ax.grid(True, linestyle=':', linewidth=0.8, alpha=0.6)

# Legend outside for a cleaner map
leg = ax.legend(loc='upper left', bbox_to_anchor=(1.02, 1.0), frameon=True, fancybox=True)
for t in leg.get_texts():
    t.set_fontsize(10)

plt.tight_layout()
plt.show()