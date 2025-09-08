import math
import numpy as np

class KanayamaController:
    def __init__(self,
                 ref_xy: np.ndarray,
                 ref_th: np.ndarray,
                 ref_v:  np.ndarray,
                 ref_w:  np.ndarray,
                 s_cum:  np.ndarray,
                 xg: float, yg: float, thg: float):
        self.ref_xy = np.asarray(ref_xy, dtype=float)
        self.ref_th = np.asarray(ref_th, dtype=float)
        self.ref_v  = np.asarray(ref_v,  dtype=float)
        self.ref_w  = np.asarray(ref_w,  dtype=float)
        self.s_cum  = np.asarray(s_cum,  dtype=float)
        self.xg, self.yg, self.thg = float(xg), float(yg), float(thg)

    @staticmethod
    def angle_wrap(th: float) -> float:
        return (th + math.pi) % (2.0 * math.pi) - math.pi

    def find_nearest_index(self, x: float, y: float) -> int:
        d2 = np.sum((self.ref_xy - np.array([x, y]))**2, axis=1)
        return int(np.argmin(d2))

    def find_lookahead_index(self, curr_idx: int, lookahead_dist: float = 0.30) -> int:
        target_s = self.s_cum[curr_idx] + lookahead_dist
        j = int(np.searchsorted(self.s_cum, target_s, side="left"))
        return int(min(j, len(self.ref_xy) - 1))

    def compute(self,
                state_ekf: np.ndarray,
                ref_idx: int,
                *,
                v_lim: float = 0.7,
                w_lim: float = 2.5,
                lookahead_dist: float = 0.30,
                kx: float = 1.2, ky: float = 2.4, kth: float = 1.6,
                l_min: float = 0.10,
                goal_radius: float = 0.40,
                turn_boost_min: float = 0.15):

        l_req = max(lookahead_dist, l_min)
        i = int(self.find_lookahead_index(ref_idx, l_req))

        xr, yr = self.ref_xy[i]
        xr = float(xr)
        yr = float(yr)
        thr = float(self.ref_th[i])
        vr  = float(self.ref_v[i])
        wr  = float(self.ref_w[i])

        x, y, th = state_ekf

        dx, dy = xr - x, yr - y
        ex  =  math.cos(th)*dx + math.sin(th)*dy
        ey  = -math.sin(th)*dx + math.cos(th)*dy
        eth = self.angle_wrap(thr - th)

        at_goal_zone = (math.hypot(x - self.xg, y - self.yg) <= goal_radius)

        if not at_goal_zone:
            v_cmd = vr*math.cos(eth) + kx*ex
            w_cmd = wr + max(vr, turn_boost_min)*(ky*ey + kth*math.sin(eth))
        else:
            dx, dy = self.xg - x, self.yg - y
            ex  =  math.cos(th)*dx + math.sin(th)*dy
            ey  = -math.sin(th)*dx + math.cos(th)*dy
            eth = self.angle_wrap(self.thg - th)
            v_cmd = 0.0 if abs(eth) > math.radians(30) else 0.6*kx*ex
            w_cmd = ky*ey + 1.2*kth*eth

        v_cmd = float(np.clip(v_cmd, -v_lim, v_lim))
        w_cmd = float(np.clip(w_cmd, -w_lim,  w_lim))
        return v_cmd, w_cmd, i
