import math
import numpy as np

class UnicycleEKF:
    """Minimal EKF (prediction-only) for a unicycle: state = [x, y, th]."""

    def __init__(self, x0: np.ndarray, P0: np.ndarray, Q_u: np.ndarray):
        self.x = np.array(x0, dtype=float).reshape(3)
        self.P = np.array(P0, dtype=float).reshape(3, 3)
        self.Q_u = np.array(Q_u, dtype=float).reshape(2, 2)

    @staticmethod
    def angle_wrap(th: float) -> float:
        return (th + math.pi) % (2.0 * math.pi) - math.pi

    def predict(self, v: float, w: float, dt: float):
        x, y, th = self.x

        x_next = x + v * math.cos(th) * dt
        y_next = y + v * math.sin(th) * dt
        th_next = self.angle_wrap(th + w * dt)

        # Jacobians
        F = np.array([
            [1.0, 0.0, -v * math.sin(th) * dt],
            [0.0, 1.0,  v * math.cos(th) * dt],
            [0.0, 0.0,  1.0]
        ], dtype=float)

        G = np.array([
            [dt * math.cos(th), 0.0],
            [dt * math.sin(th), 0.0],
            [0.0,               dt ]
        ], dtype=float)

        P_next = F @ self.P @ F.T + G @ self.Q_u @ G.T

        self.x = np.array([x_next, y_next, th_next], dtype=float)
        self.P = P_next
        return self.x, self.P
