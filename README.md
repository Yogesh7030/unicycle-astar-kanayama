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
