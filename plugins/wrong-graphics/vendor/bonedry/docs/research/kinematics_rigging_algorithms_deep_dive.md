# Algorithmic Deep Dive: Headless Rigging, Kinematics & Procedural Animation

*Implementation-grade equations, data structures, numerical traps, and pure-Rust/WASM design notes for the 7 core algorithms behind a Forma-grade kinematics & animation engine.*

---

## 1. Exact Mass, CoM & Inertia Tensor of Watertight Polyhedra
*(Blow & Binstock 2004; Mirtich 1996)*

When rigging CAD or `forma` assemblies for MuJoCo (`.mjcf`), ROS 2 (`.urdf`), or XPBD dynamics, bounding-box inertia approximations ruin simulation accuracy. For any watertight triangle mesh with constant density $\rho$, the exact mass properties are computed in a **single $O(F)$ pass** using signed tetrahedra against a local reference point $\mathbf{p}_{\text{ref}}$ (always use the vertex mean, *never* the world origin, to prevent catastrophic floating-point cancellation on off-origin parts!).

### Exact Equations
1. **Canonical Unit Tetrahedron Covariance** ($\mathbf{v}_0 = \mathbf{0}, \mathbf{v}_1 = \hat{\mathbf{x}}, \mathbf{v}_2 = \hat{\mathbf{y}}, \mathbf{v}_3 = \hat{\mathbf{z}}$):
   $$C_{\text{canon}} = \begin{bmatrix} 1/60 & 1/120 & 1/120 \\ 1/120 & 1/60 & 1/120 \\ 1/120 & 1/120 & 1/60 \end{bmatrix}$$
2. **Per-Triangle Accumulation:** For each triangle $(\mathbf{a}, \mathbf{b}, \mathbf{c})$ shifted by $\mathbf{p}_{\text{ref}}$ ($\mathbf{w}_1 = \mathbf{a} - \mathbf{p}_{\text{ref}}$, etc.):
   - Form matrix $A = [\mathbf{w}_1 \;\; \mathbf{w}_2 \;\; \mathbf{w}_3]$ and signed determinant $d = \det(A) = \mathbf{w}_1 \cdot (\mathbf{w}_2 \times \mathbf{w}_3)$.
   - Signed volume: $V_i = d / 6$.
   - Tetrahedron centroid (relative to $\mathbf{p}_{\text{ref}}$): $\bar{\mathbf{x}}_i = \frac{1}{4}(\mathbf{w}_1 + \mathbf{w}_2 + \mathbf{w}_3)$.
   - Accumulate: $V \mathrel{+}= V_i$, $\mathbf{m}_1 \mathrel{+}= V_i \bar{\mathbf{x}}_i$, and $C \mathrel{+}= d \cdot A \, C_{\text{canon}} \, A^T$.
3. **Shift to Center of Mass & Convert to Inertia Tensor:**
   - $\mathbf{c}_{\text{rel}} = \mathbf{m}_1 / V$, $\mathbf{c}_{\text{world}} = \mathbf{p}_{\text{ref}} + \mathbf{c}_{\text{rel}}$, mass $m = \rho V$.
   - Parallel-axis shift to CoM: $C_{\text{com}} = \rho C - m \, \mathbf{c}_{\text{rel}} \mathbf{c}_{\text{rel}}^T$.
   - Exact $3\times 3$ inertia tensor about CoM:
     $$I = \operatorname{tr}(C_{\text{com}}) \mathbf{1}_3 - C_{\text{com}}$$
4. **Principal-Axis Diagonalization (for MJCF `diaginertia` & XPBD):**
   - Run 6–10 sweeps of $3\times 3$ **cyclic Jacobi eigendecomposition** on symmetric $I = R \, \operatorname{diag}(I_x, I_y, I_z) \, R^T$ (ensuring $\det(R) = +1$ so $R \in \mathbb{SO}(3)$ converts cleanly to a unit quaternion).
   - **Numerical Guard:** Clamp tiny negative/zero eigenvalues on thin shells to $\epsilon_I = 10^{-6} m r_{\text{bbox}}^2$ so $I^{-1}$ never explodes.

---

## 2. Closed-Loop Mechanical Linkages, Pistons & Gears via Rigid-Body XPBD
*(Müller, Macklin, Chentanez, Jeschke & Kim, SCA 2020)*

Standard tree kinematics (URDF / FK) break on **4-bar linkages, slider-crank pistons, parallel grippers, and geared differentials**. Rigid-body **Extended Position Based Dynamics (XPBD)** solves arbitrary open *and* closed-loop constraints—from infinitely stiff linkages ($\alpha = 0$) to compliant springs/motors ($\alpha > 0$)—using only **two projection primitives**.

### Core Primitives (Evaluated in Diagonal Principal-Inertia Rest Space)
Given two rigid bodies with world positions $\mathbf{x}_1, \mathbf{x}_2$, orientations $\mathbf{q}_1, \mathbf{q}_2$, inverse masses $m_1^{-1}, m_2^{-1}$, and local diagonal inverse inertia tensors $I_1^{-1}, I_2^{-1}$:

1. **Positional Constraint** (corrects world offset $\Delta\mathbf{x} = c\,\mathbf{n}$ between attachment offsets $\mathbf{r}_1, \mathbf{r}_2$ from each CoM):
   $$w_i = \frac{1}{m_i} + (\mathbf{r}_i \times \mathbf{n})^T I_i^{-1} (\mathbf{r}_i \times \mathbf{n}), \qquad \Delta\lambda = \frac{-c - \tilde{\alpha}\lambda}{w_1 + w_2 + \tilde{\alpha}}, \qquad \tilde{\alpha} = \frac{\alpha}{h^2}$$
   With positional impulse $\mathbf{p} = \Delta\lambda\,\mathbf{n}$:
   $$\mathbf{x}_1 \mathrel{+}= \frac{\mathbf{p}}{m_1}, \qquad \mathbf{x}_2 \mathrel{-}= \frac{\mathbf{p}}{m_2}, \qquad \mathbf{q}_1 \mathrel{+}= \tfrac{1}{2}[I_1^{-1}(\mathbf{r}_1 \times \mathbf{p}), 0]\,\mathbf{q}_1, \qquad \mathbf{q}_2 \mathrel{-}= \tfrac{1}{2}[I_2^{-1}(\mathbf{r}_2 \times \mathbf{p}), 0]\,\mathbf{q}_2$$
   *(Re-normalize $\mathbf{q}_1, \mathbf{q}_2$ after every update; transform $\mathbf{r}_i \times \mathbf{n}$ into local principal frame so $I_i^{-1}$ is a 3-float multiply!)*

2. **Angular Constraint** (corrects rotation vector $\Delta\mathbf{q} = \theta\,\mathbf{n}$):
   $$w_i = \mathbf{n}^T I_i^{-1} \mathbf{n}, \qquad \Delta\lambda = \frac{-\theta - \tilde{\alpha}\lambda}{w_1 + w_2 + \tilde{\alpha}}, \qquad \mathbf{p} = \Delta\lambda\,\mathbf{n}$$
   $$\mathbf{q}_1 \mathrel{+}= \tfrac{1}{2}[I_1^{-1}\mathbf{p}, 0]\,\mathbf{q}_1, \qquad \mathbf{q}_2 \mathrel{-}= \tfrac{1}{2}[I_2^{-1}\mathbf{p}, 0]\,\mathbf{q}_2$$

### Every Mechanical Joint Built From Just Those Two Operations
| Joint / Mechanism | Constraints Applied Per Substep |
|---|---|
| **Fixed / Weld** | Positional anchor ($\mathbf{r}_1 = \mathbf{r}_2$) + angular $\Delta\mathbf{q} = 2\,\operatorname{vec}(\mathbf{q}_1 \mathbf{q}_2^{-1})$ |
| **Hinge (Revolute) + Limits + Motor** | Positional anchor + align hinge axes $\Delta\mathbf{q}_{\text{hinge}} = \mathbf{a}_1 \times \mathbf{a}_2$ + `LimitAngle(a1, b1, b2, lo, hi)` + optional drive $\Delta\mathbf{q}_{\text{drive}} = \mathbf{b}_{\text{target}} \times \mathbf{b}_2$ |
| **Slider (Prismatic)** | Fixed orientation + positional projection only perpendicular to slide axis $\mathbf{a}_1$ + scalar stroke clamp $s \in [s_{\min}, s_{\max}]$ |
| **Ball-in-Socket (Swing + Twist)** | Positional anchor + swing limit on $[\mathbf{a}_1 \times \mathbf{a}_2, \mathbf{a}_1, \mathbf{a}_2]$ + decoupled twist limit around bisector $\mathbf{n} = \operatorname{norm}(\mathbf{a}_1 + \mathbf{a}_2)$ |
| **Hydraulic Piston** | Cylinder & rod each hinged to mounts + prismatic slider between cylinder & rod + stroke motor drive |
| **Gear Ratio Couple** | Scalar angular error $c = (\theta_2 - \theta_{2,0}) - \rho(\theta_1 - \theta_{1,0})$ projected along each gear's spin axis with ratio $\rho = -z_1/z_2$ |
| **Closed 4-Bar / Parallel Gripper** | Simply add all 4 hinge joints (zero tree restriction!) — Gauss–Seidel substeps (`10–20` substeps/frame) close the loop to $< 10^{-5}\text{ m}$ |

> [!TIP]
> **Free Structural Load Lint:** XPBD recovers exact reaction forces $\mathbf{f} = \lambda \mathbf{n}/h^2$ and joint torques $\boldsymbol{\tau} = \lambda \mathbf{n}/h^2$ directly from the accumulated Lagrange multipliers—flagging overloaded actuators or jammed linkages automatically!

---

## 3. Selectively Damped Least Squares (SDLS) IK + Null-Space Task Hierarchy
*(Buss & Kim 2005; Nakamura & Hanafusa 1986)*

Plain Jacobian pseudoinverse blows up near outstretched limbs (singularities), and uniform Damped Least Squares ($\Delta\theta = J^T(JJ^T + \lambda^2 I)^{-1}\mathbf{e}$) forces a brittle global $\lambda$ trade-off between sluggish convergence and oscillation. **SDLS** adapts damping **per singular mode** using the exact cancellation ratio between joints.

### Exact SDLS Algorithm (Per Iteration)
1. Compute the $3k \times n$ geometric Jacobian $J$ (column $j$ for revolute joint $j$ affecting effector $\ell$ is $\mathbf{a}_j \times (\mathbf{s}_\ell - \mathbf{p}_j)$; for prismatic joint $j$, simply $\mathbf{a}_j$).
2. Compute thin SVD: $J = U \, \operatorname{diag}(\sigma_1, \dots, \sigma_r) \, V^T$.
3. Project target error onto left singular vectors: $\alpha_i = \mathbf{u}_i^T \mathbf{e}$.
4. For each nonzero singular mode $i$:
   - Compute aggregate task-vector norm: $N_i = \sum_{\ell=1}^{k} \|\mathbf{u}_{\ell, i}\|_2$.
   - Compute sum of individual joint contributions (cancellation detector):
     $$M_i = \frac{1}{\sigma_i} \sum_{\ell=1}^{k} \sum_{j=1}^{n} |v_{j,i}| \left\|\frac{\partial \mathbf{s}_\ell}{\partial \theta_j}\right\|_2$$
   - When $M_i \gg N_i$, joints are fighting each other near a singularity! Set per-mode angle cap:
     $$\gamma_i = \min\!\left(1, \frac{N_i}{M_i}\right) \gamma_{\max} \qquad (\text{typically } \gamma_{\max} = \pi/4)$$
   - Clamp mode step in $\ell_\infty$ norm (rotational DOFs only; prismatic DOFs stay unclamped):
     $$\boldsymbol{\phi}_i = \operatorname{ClampMaxAbs}\!\left(\frac{\alpha_i}{\sigma_i}\mathbf{v}_i,\; \gamma_i\right)$$
5. Sum & final clamp: $\Delta\boldsymbol{\theta} = \operatorname{ClampMaxAbs}\!\left(\sum_i \boldsymbol{\phi}_i,\; \gamma_{\max}\right)$, then clamp $\boldsymbol{\theta} + \Delta\boldsymbol{\theta}$ to joint box limits $[\boldsymbol{\theta}_{\min}, \boldsymbol{\theta}_{\max}]$.

### Multi-Priority Null-Space Stacking (End-Effector + CoM Balance + Gaze)
For a high-priority task $(J_1, \mathbf{e}_1)$ (e.g., planted feet / gripper TCP) and secondary task $(J_2, \mathbf{e}_2)$ (e.g., center-of-mass balance or preferred rest posture $\mathbf{e}_2 = k_p(\boldsymbol{\theta}_{\text{rest}} - \boldsymbol{\theta})$):
$$\Delta\boldsymbol{\theta} = J_1^{\#} \mathbf{e}_1 + \underbrace{(I - J_1^{\#} J_1)}_{P_1 \text{ (null space)}} J_2^{\#} \left(\mathbf{e}_2 - J_2 J_1^{\#} \mathbf{e}_1\right)$$
where $J^{\#}$ is the DLS/SDLS damped pseudoinverse. Secondary tasks move the body smoothly **without disturbing primary contacts by even a millimeter**.

---

## 4. Automatic Organic Skinning: Geodesic Voxel Binding vs. Bone Heat in Pure Rust
*(Dionne & de Lasa, SCA 2013 / TVCG 2014; Baran & Popović, SIGGRAPH 2007)*

| Property | Bone Heat (*Pinocchio* 2007) | Geodesic Voxel Binding (Dionne & de Lasa 2013) |
|---|---|---|
| **Core Solver** | Sparse Cholesky on cotangent Laplacian $(-\Delta + H) w_i = H p_i$ | Sparse voxelization + multi-source Dijkstra per bone |
| **Dirty / Multi-Shell Meshes** | Fails or leaks across disconnected / non-manifold geometry | **Survives non-manifold, open, self-intersecting & layered clothing meshes** |
| **Pure-Rust / WASM Complexity** | Needs sparse SPD factorization (`faer` / `sprs`) + interior ray visibility | **~250 lines of zero-dependency Rust**, trivially parallelized per bone |
| **Interactive Stiffness Tuning** | Must re-solve PDE | **Decoupled:** change $\alpha$ in $O(V)$ without re-running Dijkstra! |

### Exact Geodesic Voxel Binding Algorithm (Recommended Pure-Rust Default)
1. **Sparse Interior Voxelization:** Voxelize mesh bounding box at resolution $R$ (default $128^3$ or $256^3$); mark triangle-intersecting voxels as `Boundary`; flood-fill from outer padding to label `Exterior`; remaining cells are `Interior`. Keep only `non-exterior` (`Boundary | Interior`) voxels in a compact flat array + hash/octree map.
2. **Per-Bone Geodesic Distance (26-Connected Dijkstra):**
   - For each bone segment $b_i$, rasterize the segment into `non-exterior` voxels (if a bone lies slightly outside due to coarse placement, snap to nearest `non-exterior` voxel), initialize $d_v^i = 0$ and push to a binary min-heap.
   - Relax 26-neighbors using exact Euclidean step lengths ($1, \sqrt{2}, \sqrt{3}$ scaled by voxel pitch $h$).
3. **Sub-Voxel Compensated Weight Formula:**
   - Look up voxel $v$ containing vertex $j$, add sub-voxel offset, and normalize by bounding-box diagonal $D$:
     $$d_{ij} = \max\!\left(\epsilon,\; \frac{d_v^i + \|\mathbf{p}_{\text{vertex}, j} - \mathbf{p}_{\text{voxel}, v}\|}{D}\right)$$
   - Evaluate falloff with smoothness/stiffness knob $\alpha \in [0, 1]$ (higher $\alpha \implies$ crisper local falloff):
     $$\omega_{ij} = \left(\frac{1}{(1-\alpha) d_{ij} + \alpha d_{ij}^2}\right)^2$$
4. **glTF 4-Influence Pruning:** Keep the top 4 bones by $\omega_{ij}$ per vertex, re-normalize $\tilde{w}_{ij} = \omega_{ij} / \sum_{k=1}^4 \omega_{kj}$, and pack directly into `JOINTS_0` (`u8`/`u16`) + `WEIGHTS_0` (`f32`).

---

## 5. Optimized Centers of Rotation (CoR) Skinning & Swing–Twist Bone Baking
*(Le & Hodgins, SIGGRAPH 2016)*

Linear Blend Skinning (LBS) suffers from **candy-wrapper volume collapse** under twist; Dual Quaternion Skinning (DQS) prevents collapse but causes **joint bulging** on elbows/knees. **CoR Skinning** solves both while remaining fast and direct.

### Precomputation (Once at Bind Time — Independent of Pose!)
1. **Pairwise Weight Similarity Kernel** (measures whether vertices $p$ and $v$ share similar bone-weight *ratios* even across multi-bone branching joints):
   $$s(\mathbf{w}_p, \mathbf{w}_v) = \sum_{j \neq k} w_{pj} w_{pk} w_{vj} w_{vk} \exp\!\left(-\frac{(w_{pj} w_{vk} - w_{pk} w_{vj})^2}{\sigma^2}\right) \qquad (\sigma \approx 0.1)$$
2. **Area-Weighted Precomputed Center of Rotation $\mathbf{p}_i^*$:**
   $$\mathbf{p}_i^* = \frac{\sum_{T=(\alpha\beta\gamma)} s(\mathbf{w}_i, \bar{\mathbf{w}}_T)\, \bar{\mathbf{v}}_T \, a_T}{\sum_{T=(\alpha\beta\gamma)} s(\mathbf{w}_i, \bar{\mathbf{w}}_T) \, a_T}$$
   where $\bar{\mathbf{v}}_T = \frac{1}{3}(\mathbf{v}_\alpha + \mathbf{v}_\beta + \mathbf{v}_\gamma)$, $\bar{\mathbf{w}}_T = \frac{1}{3}(\mathbf{w}_\alpha + \mathbf{w}_\beta + \mathbf{w}_\gamma)$, and $a_T$ is triangle area.
   - **Acceleration (seconds, not hours):** Cluster vertices in weight space into $\approx \sqrt{V}$ clusters to seed approximate nearest neighbors, then expand a **triangle-adjacency BFS** stopping whenever $s(\mathbf{w}_i, \bar{\mathbf{w}}_T) < 10^{-4}$ (parallelized across vertices).

### Runtime Evaluation (Per Vertex)
1. Blend rotation via hemisphere-aligned QLERP: $\mathbf{q}_p = \operatorname{norm}\!\left(\sum_j w_{pj}\,\operatorname{sign}(\mathbf{q}_j \cdot \mathbf{q}_{\text{ref}})\,\mathbf{q}_j\right) \to R_p$.
2. Compute LBS-displaced center of rotation and rigid translation:
   $$\mathbf{t}_p = \sum_{j=1}^{m} w_{pj}(R_j \mathbf{p}_i^* + \mathbf{t}_j) - R_p \mathbf{p}_i^*, \qquad \mathbf{v}_i' = R_p \mathbf{v}_i + \mathbf{t}_i$$

### Automatic Twist-Bone Baking (For LBS-Only Game Engines)
Standard glTF 2.0 / Three.js / Godot / Unity run LBS in vertex shaders. To eliminate forearm/upper-arm candy-wrapper artifacts without custom shaders, auto-insert $K$ twist bones along limb axis $\hat{\mathbf{u}}$ using exact **Swing–Twist Quaternion Decomposition**:
- Given local bone rotation $\mathbf{q} = (w, \mathbf{v})$, project imaginary part onto bone axis $\hat{\mathbf{u}}$:
  $$\mathbf{q}_{\text{twist}} = \operatorname{norm}\!\big(w,\; (\mathbf{v} \cdot \hat{\mathbf{u}})\,\hat{\mathbf{u}}\big), \qquad \mathbf{q}_{\text{swing}} = \mathbf{q}\,\mathbf{q}_{\text{twist}}^{-1}$$
- Distribute fractions $\frac{1}{K}\theta_{\text{twist}}, \dots, \frac{K}{K}\theta_{\text{twist}}$ smoothly across the twist bones and bake into standard glTF animation channels!

---

## 6. Swept Inter-Part Collision Detection (Rotational Conservative Advancement)
*(Mirtich 1996; Redon et al. 2002; Zhang et al. 2006)*

Naive keyframe-by-keyframe overlap tests miss **fast-spinning gears, snapping robot arms, and thin linkages** tunneling through each other between samples. **Conservative Advancement (CA)** guarantees **zero missed collisions** across continuous motion $[t_0, t_1]$.

### Exact Rotational Time-of-Impact Bound
For any two non-adjacent rigid links $A, B$ moving over interval $[t_0, t_1]$ with linear velocities $\mathbf{v}_A, \mathbf{v}_B$, angular velocities $\boldsymbol{\omega}_A, \boldsymbol{\omega}_B$, and precomputed maximum radii $r_{\max, A}, r_{\max, B}$ from each link's CoM:
1. Initialize $t \leftarrow t_0$.
2. Query closest distance $d(A(t), B(t))$ and separating unit normal $\mathbf{n}$ (via **GJK** on convex hulls or BVH distance query on triangle meshes).
3. If $d \le \epsilon_{\text{tol}}$: **report exact swept collision at time $t$ and contact point!** (Feed directly to lint + red highlight in the 8-frame contact sheet!)
4. Upper-bound the closing speed of *any* point on $A$ toward *any* point on $B$:
   $$v_{\max} = \max\!\big(0,\; (\mathbf{v}_A - \mathbf{v}_B) \cdot \mathbf{n}\big) + r_{\max, A}\|\boldsymbol{\omega}_A\| + r_{\max, B}\|\boldsymbol{\omega}_B\|$$
5. If $v_{\max} \le 10^{-8}$, bodies cannot approach on $[t, t_1]$ → **provably collision-free!**
6. Otherwise advance safely: $t \leftarrow t + \frac{d}{v_{\max}}$. Repeat until $t \ge t_1$.

> [!NOTE]
> **Broadphase Pruning:** Before running CA on a pair $(A, B)$, construct a **Swept AABB** for each link over $[t_0, t_1]$ by expanding the linear hull of its start/end AABBs by $\Delta r_{\text{rot}} = r_{\max}(1 - \cos(\min(\pi, \|\boldsymbol{\omega}\|\Delta t / 2)))$ (or simply bounding sphere swept capsule). Only pairs whose swept AABBs overlap ever invoke GJK/CA—making full-clip collision lint run in **a few milliseconds**!

---

## 7. Exact $\mathbb{SO}(3)$ Spring Inertialization & Animation Lint Numerical Traps
*(Holden 2021; Bollo 2017; `4DHumanQA` 2025; `animsmith` 2026)*

### 7.1 Unconditionally Stable Critically Damped Springs on $\mathbb{R}^3$ and $\mathbb{SO}(3)$
Parameterizing springs by **`halflife`** $t_{1/2}$ (intuitive seconds to decay halfway) instead of fragile `(stiffness, damping)` pairs:
$$y = \frac{2 \ln 2}{t_{1/2} + 10^{-5}}, \qquad e = \exp(-y\,\Delta t)$$
- **Scalar / Vector ($\mathbb{R}^3$) exact step** (zero overshoot, exact at *any* $\Delta t$):
  $$\mathbf{j}_1 = \mathbf{v} + y\,\mathbf{x}, \qquad \mathbf{x}' = e(\mathbf{x} + \mathbf{j}_1 \Delta t), \qquad \mathbf{v}' = e(\mathbf{v} - \mathbf{j}_1 y\,\Delta t)$$
- **Quaternion ($\mathbb{SO}(3)$) inertialization & spring-bone step:**
  1. Compute shortest-arc rotational offset $\mathbf{q}_{\text{off}} = \mathbf{q}_{\text{curr}} \mathbf{q}_{\text{target}}^{-1}$ (flip sign if $w < 0$).
  2. Map into $\mathfrak{so}(3)$ rotation vector: $\mathbf{x} = \operatorname{quat\_log}(\mathbf{q}_{\text{off}}) = 2 \cdot \operatorname{atan2}(\|\mathbf{v}\|, w)\,\frac{\mathbf{v}}{\|\mathbf{v}\|}$.
  3. Advance $(\mathbf{x}, \boldsymbol{\omega}_{\text{off}})$ with the exact $\mathbb{R}^3$ critically damped decay above!
  4. Map back: $\mathbf{q}_{\text{shown}} = \operatorname{quat\_exp}(\mathbf{x}')\,\mathbf{q}_{\text{target}}$.

### 7.2 Numerical Traps in Animation Quality Linting
1. **Log Dimensionless Jerk (`LDLJ`) Noise Amplification Trap:**
   - Formula: $\text{LDLJ} = -\ln\!\left(\frac{T^5}{L^2} \int_0^T \|\dddot{\mathbf{p}}(t)\|^2 dt\right)$.
   - **Trap:** Taking raw 3rd finite differences on 30 fps quantized glTF keyframes explodes with $1/\Delta t^6$ noise!
   - **Fix:** Evaluate analytic 3rd derivatives from a **smoothing cubic B-spline / Savitzky–Golay polynomial fit** (or directly from procedural clip curves before quantization) and check both global `LDLJ` and peak per-frame $|\dddot{\mathbf{p}}|$ spikes.
2. **Quaternion Hemisphere Continuity (`quat-flip`):**
   - Because $\mathbf{q}$ and $-\mathbf{q}$ represent the same rotation, exporting $\mathbf{q}_{k-1} \cdot \mathbf{q}_k < 0$ makes runtime SLERP spin $360^\circ - \theta$ the wrong way! Always enforce $\mathbf{q}_k \leftarrow -\mathbf{q}_k$ whenever $\mathbf{q}_{k-1} \cdot \mathbf{q}_k < 0$ during export (and lint imported clips for it).
3. **Travel-Cancelled Foot-Slide Lint (`animsmith` + `ReConForM`):**
   - Detect stance intervals where foot height $z_{\text{foot}}(t) \le \max(0.03\text{ m}, 0.01 H)$ and vertical speed $|\dot{z}_{\text{foot}}| \le v_{z,\max}$.
   - For root-motion clips, measure world horizontal speed $\|\dot{\mathbf{p}}_{\text{foot}, xy}\|$; for in-place clips declaring `speed_mps`, subtract declared travel velocity $\mathbf{v}_{\text{decl}}$ first: $\|\dot{\mathbf{p}}_{\text{foot}, xy} + \mathbf{v}_{\text{decl}}\| \le 0.3\text{ m/s}$ (or $0.1\% H/\text{s}$ for high-precision retargeting).
4. **Loop Seam Velocity & Rotation Continuity:**
   - Checking only pose closure $\|\mathbf{p}(T) - \mathbf{p}(0)\| < 0.01\text{ m}$ misses the classic **once-per-cycle speed hitch**! Always check incoming vs. outgoing linear velocity ($\Delta v \le 0.1\text{ m/s}$) and angular velocity ($\Delta\omega \le 5^\circ/\text{s}$) across the wrap seam.
