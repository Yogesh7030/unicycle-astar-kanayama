## Contents

* [Setup](#setup)
* [Pipeline](#pipeline)

  * [1) Grid and Coordinates](#1-grid-and-coordinates)
  * [2) Obstacles and Inflation](#2-obstacles-and-inflation)
  * [3) Global Planning (A\*)](#3-global-planning-a)
  * [4) Prune Collinear Vertices](#4-prune-collinear-vertices)
  * [5) Densify (Bresenham)](#5-densify-bresenham)
  * [6) Reference Headings, Curvature, Speeds](#6-reference-headings-curvature-speeds)
  * [7) Kanayama Mid-Level Controller](#7-kanayama-midlevel-controller)
  * [8) Unicycle Kinematics + EKF (Prediction)](#8-unicycle-kinematics--ekf-prediction)

---

## Setup

```bash
# (recommended) create a venv first
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux/macOS:
source .venv/bin/activate

pip install -r requirements.txt
```

---

## Pipeline

### 1) Grid and Coordinates

* Occupancy values: **0 = free**, **1 = obstacle**, **–1 = unknown**.
* Grid resolution $r$ \[m/cell], grid size $H \times W$ cells.
* Convert **cell $(c_x,c_y)$** → **world $(x,y)$** (origin at **bottom-left**):

$$
\begin{aligned}
x &= (c_x + 0.5)\,r \\
y_{\text{math}} &= (H - 1 - c_y) + 0.5 \\
y &= y_{\text{math}}\, r
\end{aligned}
$$

---

### 2) Obstacles and Inflation

* Inflate obstacles by the robot radius $R$ (Minkowski sum). In grid cells:

$$
\mathrm{cell\_radius} = \lceil R/r \rceil
$$

* Practically: binary dilation with a circular structuring element of `cell_radius`.

---

### 3) Global Planning (A\*)

* **Neighbors**: 8-connected (N, S, E, W, and diagonals).
* **Step cost**:

$$
\text{cost} =
\begin{cases}
\sqrt{2} & \text{diagonal}\\
1 & \text{axial}
\end{cases}
+
\begin{cases}
p_{\text{unk}} & \text{if raw cell} = -1\\
0 & \text{otherwise}
\end{cases}
$$

* **Heuristic** (octile distance, consistent for 8-connected):

$$
h = (d_x + d_y) + (\sqrt{2}-2)\,\min(d_x,d_y),
\quad
d_x = |x-g_x|\; d_y = |y-g_y|
$$

* **Corner-cutting guard** for diagonal steps $(d_x,d_y)\in\{\pm1\}^2$:
  forbid if either of the axis-adjacent cells is an obstacle:

$$
\text{blocked if}\; \text{occ}(x+d_x,y)=1 \;\text{or}\; \text{occ}(x,y+d_y)=1
$$

---

### 4) Prune Collinear Vertices

Remove middle point $p_1$ from $(p_0,p_1,p_2)$ if they are collinear. Cross-product test:

$$
(p_1-p_0) \times (p_2-p_0) = 0
\quad\Longleftrightarrow\quad
(x_1-x_0)(y_2-y_0) = (y_1-y_0)(x_2-x_0)
$$

---

### 5) Densify (Bresenham)

Fill in all **grid cells** along each segment using **Bresenham’s line algorithm** to get unit-step cell waypoints. This yields a **dense** path in cell space.

---

### 6) Reference Headings, Curvature, Speeds

* **Headings** along dense **world** points $p_i=(x_i,y_i)$:

$$
\theta_i = \mathrm{atan2}\!\left(y_{i+1}-y_i,\, x_{i+1}-x_i\right),\quad
\theta_{N-1}=\theta_{N-2}
$$

Unwrap angles to avoid jumps.

* **Discrete signed curvature** $\kappa$ (triangle area formula):

$$
\begin{aligned}
A &= p_{i+1} - p_i,\; B = p_{i+2} - p_{i+1},\; C = p_{i+2} - p_i \\
\kappa_i &= \frac{2\, (A_x C_y - A_y C_x)}{\|A\|\,\|B\|\,\|C\| + \varepsilon}
\end{aligned}
$$

(First/last entries are copied from neighbors.)

* **Speed from curvature** (lateral accel bound $a_{\text{lat,max}}$):

$$
v_i \le \sqrt{\frac{a_{\text{lat,max}}}{|\kappa_i|+\varepsilon}}
$$

Then enforce longitudinal accel $a_{\max}$ with a forward pass and a backward pass:

$$
\begin{aligned}
v_i &\le v_{i-1} + a_{\max}\,T_s \\
v_i &\le v_{i+1} + a_{\max}\,T_s
\end{aligned}
$$

* **Angular rate**:

$$
\omega_i = v_i\,\kappa_i
$$

---

### 7) Kanayama Mid-Level Controller

Select a **lookahead index** by arc-length $s$ (cumulative segments $s_{\text{cum}}$):

$$
i = \min\{j \mid s_{\text{cum}}(j) \ge s_{\text{cum}}(\text{curr}) + L_d\}
$$

Define **body-frame errors** to the target pose $(x_r,y_r,\theta_r)$:

$$
\begin{aligned}
e_x &= \cos\theta\, (x_r-x) + \sin\theta\, (y_r-y) \\
e_y &= -\sin\theta\, (x_r-x) + \cos\theta\, (y_r-y) \\
e_\theta &= \mathrm{wrap}\!\left(\theta_r-\theta\right)
\end{aligned}
$$


**Control law**: 
$$
\text{with feedforward }(v_r,\omega_r)
$$

$$
\begin{aligned}
v &= v_r \cos e_\theta + k_x e_x \\
\omega &= \omega_r + v_r\big(k_y e_y + k_\theta \sin e_\theta\big)
\end{aligned}
$$

Near the goal (distance $\le$ goal\_radius), switch to **pose regulation**

> Forward-only robots can clamp $v\leftarrow \max(0, v)$.

---

### 8) Unicycle Kinematics + EKF (Prediction)

**Unicycle** (state $[x,y,\theta]$, controls $(v,\omega)$, sample time $dt$):

$$
\begin{aligned}
x^{+} &= x + v\cos\theta\, dt \\
y^{+} &= y + v\sin\theta\, dt \\
\theta^{+} &= \mathrm{wrap}\!\left(\theta + \omega\, dt\right)
\end{aligned}
$$

**EKF prediction** (no measurement update yet):

* Jacobians

$$
F=\frac{\partial f}{\partial x}=
\begin{bmatrix}
1 & 0 & v\sin\theta\, dt \\
0 & 1 & v\cos\theta\, dt \\
0 & 0 & 1
\end{bmatrix},
\qquad
G=\frac{\partial f}{\partial u}=
\begin{bmatrix}
\cos\theta\, dt & 0 \\
\sin\theta\, dt & 0 \\
0 & dt
\end{bmatrix}.
$$

$$
\text{Covariance propagation (control noise } Q_u \text{ in } (v,\omega)\text{): }\;
P^{+}=F\,P\,F^{\top}+G\,Q_u\,G^{\top}
$$

$$
\text{with feedforward }(v_r,\omega_r)
$$

---



