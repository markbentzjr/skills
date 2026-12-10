# Deep Research: Headless Rigging, Kinematics & Procedural Animation

*Papers, game pipelines, mechanical & robotics kinematics, open-source Rust/C++ libraries, commercial landscape, animation lint metrics, and a Forma-style pure-Rust/WASM/MCP engine blueprint targeting Three.js, Godot 4, Unity, Unreal Engine 5, ROS 2 (URDF), and MuJoCo (MJCF).*

---

## 1. Strategic White Space: Why This Engine Matters

Today, turning a static 3D model (from **`forma`**, CAD, photogrammetry, or AI mesh gen) into a cleanly rigged, physically verified, engine-ready animated asset forces teams into one of three broken paths:

1. **Heavy DCC Monoliths:** Blender (`Rigify` / `Auto-Rig Pro` \$50) or Maya (`mGear` / `Advanced Skeleton`) — ~1 GB+ GUI stacks, fragile `DEF-` bone hierarchies, manual twist-bone baking, inconsistent glTF/FBX axis conversions, and zero native closed-loop robotics support.
2. **Cloud Humanoid-Only Auto-Riggers:** Adobe Mixamo (humanoids only, no GLB upload/download, license restricts asset-pack redistribution), AccuRIG (Windows desktop, humanoids only), Meshy/Tripo (credit-gated cloud black boxes), or UniRig (MIT neural rigger, requires Blender + NVIDIA GPU). None handle **mechanical assemblies, pistons, 4-bar linkages, gears, grippers, turntables, or arbitrary non-humanoid creatures**.
3. **Fragmented Robotics Formats:** Engineering teams either author **URDF** (strictly a tree—cannot represent closed-loop linkages, tendons, or real motor dynamics) or hand-edit **MuJoCo MJCF** XML and **OpenUSD `UsdPhysics`** separately, causing immediate drift between CAD (`forma`), simulation, and game engines.

**The Unclaimed Opportunity:** A **~1.5–2.5 MB pure-Rust (Native + WASM) headless rigging, kinematics & procedural animation engine** (natural direct companion to **`forma`**) with:
- A **~500-token declarative Pipe DSL + GBNF grammar** + 4-tool MCP (`eval`, `inspect`, `tx`, `export`).
- **Dual-domain rigor:** Exact rigid mechanical kinematics (hinges, sliders, gear trains, pistons, closed-loop 4-bar/parallel linkages, mass/inertia auto-computed from watertight `forma` meshes) **and** organic skeletal rigging (Geodesic Voxel / Bone-Heat / BBW skinning + CoR/DQS/LBS).
- **Procedural motion clips from compact rules** (exploded views, turntables, actuators, spring-damper transitions, Overgrowth-style stride-synced locomotion, inertialization).
- **Deterministic zero-ML-weight animation & physics lint** (`animsmith`-grade hygiene + foot-sliding + Log Dimensionless Jerk + swept BVH inter-part collision across the full clip).
- **~15 ms zero-GPU 8-frame contact-sheet PNG** so a VLM can inspect an entire animation arc in 1 turn, exporting `.glb`, `.usda` (`UsdSkel` + `UsdPhysics`), `.mjcf`, and `.urdf` (with explicit loss reports).

---

## 2. Auto-Rigging & Skinning: Seminal & 2025–2026 Techniques

| Technique / Paper | Core Math & Mechanism | Strengths & Trade-offs | Role in Our Engine |
|---|---|---|---|
| **Rigid Assembly Binding (`bind_rigid`)** | Assigns 100% weight per connected component / named `forma` part (`w = 1.0` to owning link), auto-computing exact volume, CoM, and inertia tensor from watertight polyhedra. | Zero distortion, exact CAD/robotics semantics, trivial export to glTF/URDF/MJCF. | **Default for mechanical, robotic & `forma` assemblies.** |
| **Bone Heat (`Pinocchio`, Baran & Popović, SIGGRAPH 2007)** | Solves surface heat equilibrium $(-\Delta + H) w_i = H p_i$ using cotangent Laplacian $\Delta$ and interior-visibility weights $H_{jj} = c/d(j)^2$. **One sparse Cholesky factorization** solves *all* bones via back-substitution; guarantees partition of unity ($\sum w_i = 1$). | Fast, smooth, resolution-independent, pure linear algebra. Requires clean connected manifold surface; struggles with overlapping loose clothing shells. | **Fast pure-Rust organic binder** for watertight meshes. |
| **Geodesic Voxel Binding (Dionne & de Lasa, SCA 2013 / TVCG 2014)** | Voxelizes input mesh into a sparse grid and computes geodesic distances from bone voxels to all non-exterior voxels. Decouples distance solve from weight falloff tuning. | **Production gold standard (Maya default):** natively survives non-manifold, non-watertight, self-intersecting, and multi-component meshes! | **Primary robust organic binder** for arbitrary imported `.glb`/`.obj` meshes. |
| **Bounded Biharmonic Weights (Jacobson et al., SIGGRAPH 2011)** | Minimizes Laplacian (biharmonic) energy subject to $w_i \ge 0$, $\sum w_i = 1$, and handle boundary conditions. | Ultra-smooth $C^1$ weights without oscillations; handles cages, points, and bones uniformly. Higher solve cost (QP per bone). | **High-quality hero organic mode** (`bind="bbw"`). |
| **Optimized Centers of Rotation (Le & Hodgins, SIGGRAPH 2016)** | Precomputes an optimal center of rotation per vertex from rest pose & skin weights; blends rigid transforms around that center at runtime. | Eliminates **both** LBS candy-wrapper collapse *and* DQS joint bulging while staying real-time and pipeline-compatible. | **Software preview & baked deformation quality reference** (+ optional twist-bone baking for LBS engines). |
| **UniRig (Zhang et al., SIGGRAPH 2025, MIT)** | Autoregressive Skeleton Tree Tokenization + bone-point cross-attention trained on Rig-XL (14k assets); +215% rigging accuracy across organic & inorganic meshes. | Impressive zero-shot skeleton inference on unrigged meshes, *but* requires Blender Python + NVIDIA GPU. | **Optional external/bridge adapter** (`import_rig`), not a core pure-Rust dependency. |

---

## 3. Kinematics, IK & Mechanical Linkages

### 3.1 Serial & Multi-Effector Inverse Kinematics
- **Analytic 2-Bone IK + Pole Vector:** Closed-form Law-of-Cosines exact solve in nanoseconds for limbs, knees, elbows, and piston linkages (zero iteration jitter; used in *Overgrowth*, `ozz-animation`).
- **FABRIK (Aristidou & Lasenby 2011, Extended 2015):** Position-only forward/backward reaching sweeps along inter-joint line segments. Fast convergence, naturally handles **multiple end-effectors, leaf joints, anthropometric rotational cones, and closed loops**, with self-collision hooks.
- **Damped Least Squares / Levenberg–Marquardt (Buss & Kim 2005):**
  $$\Delta\theta = J^T (J J^T + \lambda^2 I)^{-1} \mathbf{e}$$
  Inverts the smaller $m \times m$ task-space matrix instead of $n \times n$ joint space; singularity-safe and directly supports **weighted multi-objective tasks** (end-effector pose + CoM balance + gaze + posture regularization + null-space projection) and arbitrary prismatic/revolute robotics chains.

### 3.2 Mechanical Linkages, Closed Loops & Articulated Dynamics
- **Generalized-Coordinate Dynamics (Featherstone ABA / RNEA / CRBA):** As proven in **Inria Pinocchio** (BSD-2, C++), **DART**, and **`rapier3d::dynamics::Multibody`** (Rust), reduced coordinates enforce tree joints exactly with zero drift.
- **Closed-Loop Mechanisms (4-Bar Linkages, Slider-Crank Pistons, Parallel Grippers, Gear Trains):**
  - Open kinematic trees cannot close loops natively. Our engine should solve loops cleanly in a **MJCF-first constraint core** supporting:
    - **Coupled gear ratios:** $\theta_2 = - (z_1 / z_2) \theta_1 + \phi_0$ (pairs directly with **`forma`'s `gear(z, module=m)`**!).
    - **Equality / weld / distance constraints:** Pin-joint loop closure solved via **Lagrange-multiplier / Gauss–Seidel XPBD / DLS loop projection** at every animation sample, ensuring zero gap in 4-bar linkages and hydraulic pistons.
    - **Automatic Piston & Actuator Rigging:** `piston(base_anchor, rod_anchor)` automatically derives aim-constrained cylinder + telescoping rod transforms with stroke-limit validation.

---

## 4. Game Procedural Animation: Proven Techniques Worth Encoding in the DSL

| Game / Technique | Key Principle | DSL Primitive We Should Expose |
|---|---|---|
| **Overgrowth (David Rosen, GDC 2014)** | Replaced thousands of frames with **13 physics poses**: surveyor-wheel stride sync (zero foot-sliding at any velocity), bicubic pose interpolation, **spring-damper transitions** (landings just inject downward impulse into the crouch spring!), acceleration lean, and per-bone softness/wobble. | `walk_cycle(poses=..., stride_wheel=true, lean_gain=...)`, `spring_bone(stiffness, damping)` |
| **Rain World (Joar Jakobsson, GDC)** | **Strict one-way separation** between simple core physics simulation and cosmetic secondary layers (dangly tails/antennas never destabilize locomotion) + environment-scored limb grab targets. | `secondary_chain(bones, one_way=true)` |
| **Spore (Chris Hecker, GDC 2007 / SIGGRAPH 2008)** | **Morphology-independent animation:** semantic limb tags (`leg`, `arm`, `spine`, `head`, `grasper`) let one gait/emote generator animate 2-legged, 6-legged, or asymmetric creatures without hand-authoring per skeleton. | Semantic bone tags (`tag="leg_L"`, `tag="gripper"`) driving polymorphic gait clips |
| **Inertialization (David Bollo, *Gears of War 4*, SIGGRAPH '17 / GDC '18)** | Switches clips instantaneously and decays the initial pose/velocity offset to zero via a **non-overshooting quintic polynomial** ($x(t) = -At^5 + Bt^4 - Ct^3 + \frac{1}{2}a_0 t^2 + v_0 t + x_0$) — single-pose cost instead of double-evaluating blend trees. | `transition(mode="inertial_quintic", duration=0.25)` |
| **Spring-It-On & Exact Analytical Springs (Daniel Holden 2021; Jin et al. SIGGRAPH 2022)** | **Critically damped spring** parameterized by intuitive **`halflife`** (`decayRate = 2 ln(2) / halflife`), solved in closed form `e^(-rt)(x + (v + rx)t)` — unconditionally stable at *any* timestep `dt`, supports mid-transition interruption seamlessly. | `spring_decay(halflife=0.08)`, `spring_follow(freq_hz, damping_ratio)` |
| **CAD / Product Technical Clips** | Deterministic exploded assembly views along parent/insertion axes, smooth orbital turntables, cyclic reciprocating actuators, and step-by-step assembly sequences. | `explode(axis="auto", factor=1.8, ease="cubic")`, `turntable(turns=1)`, `actuate(joint, from, to)` |

---

## 5. Open-Source Ecosystem & Commercial Landscape

### 5.1 Key Open-Source Libraries (Rust & C++)
| Project | Language / License | What It Does Best | Gap / Takeaway for Us |
|---|---|---|---|
| **`mmannerm/animsmith`** *(2026!)* | Rust (Apache-2.0) | **Skeletal animation clip linter** for glTF/GLB & FBX: 26+ mechanical & contract-aware checks (`quat-flip`, `loop-closure`, `loop-seam-vel/rot`, `foot-slide`, `root-motion-speed`, `gait-group`, `frozen-bone`) + surgical byte repair. | **Huge validation & blueprint** for our deterministic animation lint layer! Read-only/repair tool; doesn't author rigs or kinematics. |
| **`openrr/k`** | Rust (Apache-2.0) | Pure-Rust FK & Jacobian IK over URDF kinematic chains. | Tree-only (URDF); no skinning, closed loops, procedural motion, or glTF/MJCF export. |
| **`SlimeYummy/ozz-animation-rs`** | Rust (MPL-2.0) | Deterministic SIMD/WASM skeletal playback, blending, 2-bone & aim IK. | Runtime playback only (relies on C++ `ozz-animation` offline tools; requires nightly SIMD). |
| **`rapier3d` + `parry3d`** | Rust (Apache-2.0) | Reduced-coordinate `Multibody` joints, `CCDSolver` swept continuous collision detection, BVH queries. | Ready-made pure-Rust foundation for swept inter-part collision lint & multibody simulation! |
| **`mjcf-rs`** | Rust | Pure-Rust parser for MuJoCo MJCF XML (actuators, gears, tendons, sensors, keyframes). | Great schema reference for our MJCF emitter/round-trip verification. |
| **`stack-of-tasks/pinocchio`** & **`DART`** | C++ (BSD-2) | Gold-standard Featherstone ABA/RNEA, analytical derivatives, closed-loop mechanisms, URDF/SDF/MJCF. | Heavy C++/Eigen stacks; ideal mathematical reference for our lightweight Rust kinematics kernel. |

### 5.2 Commercial & Engine Tools Landscape (2026)
| Tool | Pricing (2026) | Strengths | Gaps for Headless AI Agents |
|---|---|---|---|
| **Cascadeur** | Free (`.casc` only, non-comm); \$19/mo Indie; \$49/mo Pro | Physics-assisted keyframing, center-of-mass & ballistic auto-physics | Closed desktop GUI, no CLI/WASM/MCP, no mechanical CAD/robotics export |
| **Blender `Rigify` / `Auto-Rig Pro`** | Free / \$50 one-time | Rich metarigs, ARP adds Unity/UE/Godot export & twist-bone baking | 953 MB Blender host, brittle `DEF-` hierarchies, manual weight/rig cleanup |
| **Mixamo / AccuRIG** | Free (account / Windows app) | Fast humanoid auto-rigging & motion library | Humanoids only, no GLB in Mixamo, no robotics/mechanical joints, licensing restrictions |
| **Meshy / Tripo Auto-Rig** | Credit / \$20+/mo cloud | Fast AI biped/quadruped auto-rigging | Opaque cloud SaaS, non-deterministic, no mechanical linkages or exact lint |
| **UE5 Control Rig / Unity Animation Rigging / Godot `SkeletonModifier3D`** | Engine-bundled | Great runtime IK & procedural modifiers | Locked inside each specific engine; cannot author portable cross-engine rigs headlessly |

---

## 6. Deterministic Animation & Rig Lint (Zero-Token-When-Clean)

Combining **`animsmith`** (2026), **`4DHumanQA`** (arXiv 2505.23301, >0.91 correlation with human perceptual MOS — beating LPIPS 0.73), **`ReConForM`** (arXiv 2502.21207), and **`forma` Layer A** geometric invariants gives us a bulletproof 4-tier deterministic linter:

1. **Track & Schema Hygiene (`animsmith`-grade):**
   - `NAN_OR_INF`, `NON_MONOTONIC_TIME`, `UNNORMALIZED_QUAT`, `QUAT_HEMISPHERE_FLIP` (auto-fixable via dot-product sign flip so slerp never takes the long arc!), `NON_UNIFORM_SCALE`, `FROZEN_REQUIRED_BONE`.
2. **Loop & Kinematics Smoothness (`4DHumanQA` + `animsmith`):**
   - `LOOP_CLOSURE` (pose delta > 1 cm / 1°), `LOOP_SEAM_VEL` / `LOOP_SEAM_ROT` (linear/angular velocity jump at wrap).
   - **Log Dimensionless Jerk (`LDLJ`):**
     $$\text{LDLJ} = -\ln\!\left(\frac{(t_2 - t_1)^5}{L^2} \int_{t_1}^{t_2} \left\|\frac{d^3 x}{dt^3}\right\|^2 dt\right)$$
     Flags unphysical acceleration/jerk spikes across any joint trajectory.
   - `JOINT_LIMIT_VIOLATION` & `LOOP_CLOSURE_RESIDUAL` (4-bar/piston pin drift > tolerance).
3. **Contact & Foot-Sliding (`ReConForM` + `animsmith`):**
   - Grounded stance detection (`|y_foot - y_ground| <= 1% height` or `<= 0.03 m`); flags `FOOT_SLIDE` when horizontal stance velocity exceeds declared travel speed (`max_slide_mps`), and `FLOOR_PENETRATION` when mesh volume dips below ground plane.
4. **Swept Inter-Part Collision & Skinning Integrity:**
   - **Swept BVH / Continuous Collision Detection (`parry3d` / `rapier3d` style):** Checks every non-adjacent rigid link pair across dense motion substeps (not just keyframes!) to catch gears grinding, linkages clipping housings, or robot arms hitting their own chassis (`SWEPT_INTERPENETRATION`).
   - **Skinning Integrity:** Flags weight normalization drift (`|sum(w) - 1| > 1e-4`), >4 influences per vertex (glTF `JOINTS_0` / `WEIGHTS_0` limit), and negative/collapsed triangle Jacobians ("candy-wrapper" pinch) at extreme poses.

---

## 7. Cross-Engine & Robotics Export Contract

> [!IMPORTANT]
> **The Golden Architecture Rule (CadSyn / RobotForge / MuJoCo):**
> **Author in an MJCF + `UsdPhysics` Superset Core; emit URDF lossily with an explicit Loss Report.**
> URDF is strictly a tree (cannot express closed 4-bar linkages, tendons, spatial gear ratios, or actuator armature inertia). Authoring in a constraint-rich internal graph lets one rig export cleanly everywhere without model drift.

| Target | Format & Schema | Axis / Units | Key Features Preserved | Known Gotchas Handled Automatically |
|---|---|---|---|---|
| **Three.js / WebGPU / Godot 4** | **glTF 2.0 `.glb`** (`skins`, `animations`, morph targets, optional `KHR_animation_pointer`) | Meters, RH Y-up | Skinned/rigid hierarchies, baked closed-loop keyframes, quaternion hemisphere alignment, Godot `SkeletonProfileHumanoid` bone-map preset | Auto-enforces 4-influence weight cap, unit quats, hemisphere continuity, T-pose rest alignment |
| **Unity / Unreal Engine 5** | **`.glb` + `.usda` (`UsdSkel`)** | Unity: m LH Y-up; UE5: cm LH Z-up | Root-motion trajectory bone, baked twist bones (for LBS engines), UE5 Mannequin / Control Rig metadata | Handles UE 5.5/5.6 morph target warning vs 5.7+, explicit root-bone naming |
| **MuJoCo / Isaac Lab / Newton** | **MJCF `.xml`** + **OpenUSD (`UsdPhysics` + `mjcPhysics`)** | Meters, SI (radian compiler tag) | Nested bodies, `<equality>` closed loops, `<actuator gear="...">`, `<tendon>`, `armature`, `damping`, `frictionloss`, exact inertia tensors from `forma` meshes | Explicitly emits `<compiler angle="radian"/>`, explicit joint `axis`, contact exclusions for parent/child |
| **ROS 2 / MoveIt / RViz / PyBullet** | **URDF `.urdf`** + `export_loss_report.json` | Meters, kg, radians | Links, visual/collision meshes, `revolute`/`prismatic`/`continuous`/`fixed`, effort/velocity limits, `<mimic>` for coupled gears | Explicitly reports dropped closed-loop constraints / tendons / armature; never silently loses physics |

---

## 8. Proposed Architecture Blueprint (e.g. `Kine` / `Artic`)

```mermaid
flowchart TD
    DSL["Kine-Pipe DSL (~500 tok + GBNF)<br/>4-Tool MCP: eval / inspect / tx / export"] --> CORE["kine-core<br/>O(1) CoW Rig & Clip Store + MJCF-Superset Graph"]
    FORMA["forma .glb / polyhedra"] --> BIND["kine-bind<br/>bind_rigid (exact CoM/Inertia)<br/>Geodesic Voxel / Bone-Heat / BBW + CoR Skinning"]
    CORE --> BIND
    CORE --> SOLVE["kine-solve<br/>2-Bone IK + FABRIK + DLS Jacobian<br/>Closed-Loop Constraints (4-bar, piston, gear_ratio)"]
    CORE --> MOTION["kine-motion<br/>Explode / Turntable / Actuate / Stride-Wheel Walk<br/>Holden Analytical Springs + Bollo Inertialization"]
    BIND & SOLVE & MOTION --> LINT["kine-lint (0-tok when clean)<br/>Swept CCD Collision + Joint Limits + LDLJ Jerk<br/>Foot-Slide + Loop Seam + Skinning Collapse"]
    BIND & SOLVE & MOTION --> PREVIEW["kine-render (Zero-GPU CPU)<br/>~15 ms 8-Frame Contact Sheet PNG + Motion Trails"]
    BIND & SOLVE & MOTION --> EXP["kine-export<br/>glTF 2.0 .glb | OpenUSD UsdSkel/UsdPhysics<br/>MuJoCo .mjcf | ROS 2 .urdf (+ Loss Report)"]
```

### Example Pipe DSL Feel (~20 Lines → Rigged, Verified Mechanism or Character)
```text
units("m")

// Load multi-part assembly straight from Forma
arm = load("robot_arm.glb")
  | rig_from_parts(root="base")
  | joint("shoulder", parent="base", child="upper", type="hinge", axis=(0,1,0), range=(-90, 90))
  | joint("elbow", parent="upper", child="forearm", type="hinge", axis=(0,1,0), range=(0, 145))
  | piston("actuator", from="base:mount_a", to="upper:mount_b", stroke=(0.12, 0.38))
  | gear_couple("wrist_drive", master="elbow", slave="wrist", ratio=-2.0)
  | auto_inertia(density=2700)   // aluminum 6061 mass & exact inertia tensor from mesh volume

// Procedural pick-and-place clip via DLS IK + critically damped spring smoothing
clip = animate(arm, duration=2.4, fps=60, loop=true)
  | ik_track("wrist:tcp", path=[(0.35, 0, 0.15), (0.20, 0.25, 0.40), (0.35, 0, 0.15)], solver="dls")
  | smooth(mode="spring", halflife=0.06)
  | lint(swept_collision=true, max_ldlj_spike=true, loop_closure=true)

// Single-turn VLM critique (8-frame strip) + game + robotics export
export(arm, clip, out=["strip_8f.png", "robot_arm.glb", "robot_arm.mjcf", "robot_arm.urdf"])
```

### Signature 8-Frame Contact-Sheet Visual Loop (~15 ms, Zero GPU)
Reusing Forma's pure-Rust branchless software rasterizer (SSAO-lite + silhouette outlines + streaming Deflate):
- Renders an **8-frame horizontal or 4×2 contact-sheet PNG** evenly sampled across `[0, T]` (plus optional **bone overlay**, **CoM trajectory**, **foot-contact indicators**, and **red swept-collision highlights**).
- Lets an AI agent verify joint limits, piston alignment, foot plants, and full motion arcs in **one single tool call** (`eval(out=["strip.png", "rig.glb", "rig.mjcf"])`).

### Recommended Phased Roadmap
1. **Milestone 1 — Rigid Mechanical & Robotics Core (`forma` Killer Pairing):**
   - `bind_rigid` + exact watertight volume/CoM/inertia calculation + `hinge` / `slider` / `ball` / `gear_ratio` / `piston` / closed-loop 4-bar constraints + analytic 2-bone & DLS IK + procedural clips (`explode`, `turntable`, `actuate`, `ik_track`) + swept BVH collision lint + 8-frame contact-sheet PNG + `.glb` / `.mjcf` / `.urdf` export.
2. **Milestone 2 — Organic Auto-Rigging & Procedural Character Motion:**
   - Pure-Rust **Geodesic Voxel Binding** + **Bone Heat** skinning + **CoR / DQS** preview + **FABRIK** multi-effector chains + **Overgrowth stride-wheel locomotion** + **Holden springs / Bollo inertialization** + full `animsmith`-grade + `LDLJ` + foot-slide lint + Godot/Unity/UE5 humanoid bone-map profiles.
3. **Milestone 3 — WASM + 4-Tool MCP + `forma` / `rootcause` Bridge:**
   - Native = WASM stdio MCP (`< 1,000` token schema, GBNF grammar), direct integration with `forma` assemblies and `rootcause` biomechanical plant rigs.
