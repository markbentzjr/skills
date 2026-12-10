# BoneDry Architecture Specification

**Pure-Rust (Native + WASM, ≤ 5 MB) Headless Rigging, Kinematics & Procedural Animation Engine**

*Canonical core: meters, right-handed **Z-up**, radians internally, O(1) copy-on-write transactional state, and an **MJCF-superset constraint graph** with Forma-style modular addons.*

---

## 1. Design Principles & Core + Addons Topology

BoneDry mirrors **`../forma`**'s ergonomic and structural DNA:

1. **Lean Core + Modular Addons:** Engine-agnostic rigging, kinematics, procedural motion, deterministic lint, zero-GPU preview, and canonical glTF 2.0 `.glb` I/O live in `crates/bonedry-*`. Domain- and engine-specific exporters, rig profiles, and lint rules live in optional addon crates under `addons/bonedry-*` (e.g., `bonedry-robotics`, `bonedry-ue`, and future `bonedry-usd`, `bonedry-godot`, `bonedry-unity`, `bonedry-organic`), composed into `bonedry-cli` via Cargo features.
2. **MJCF-Superset Core → Lossy URDF Contract:** Closed-loop linkages (4-bar mechanisms, parallel grippers), coupled gear ratios, hydraulic pistons, tendons, actuators, and exact polyhedral inertia tensors are first-class IR citizens. Exporting to tree-only `.urdf` always emits an explicit `export_loss_report.json` documenting every dropped or approximated constraint.
3. **0-Token-When-Clean Deterministic Lint:** Clean rigs and clips emit zero lint noise; warnings/errors emit structured, compact machine-actionable diagnostics (and exact collision time-of-impact + world contact points).
4. **Fused Single-Turn Visual Critique:** `eval(out=["strip_8f.png", "arm.glb", "arm.mjcf", "arm.urdf"])` executes bind → solve → motion → lint → zero-GPU 8-frame contact-sheet PNG + multi-format export in one call.
5. **Native = WASM Parity:** Zero GPU, zero C FFI, deterministic `f64` math, compiling cleanly to both native targets and `wasm32-unknown-unknown`.

```mermaid
flowchart TD
    CLI["bonedry-cli (CLI + 4-Tool MCP)<br/>features: robotics, ue, (future: usd, godot, unity, organic)"]

    subgraph Core ["Core Engine (crates/)"]
        CORE["bonedry-core<br/>f64 Math + SVD + TriMesh + RigGraph + Clip<br/>CoW TxStore + BoneDry-Pipe DSL + Addon Traits"]
        BIND["bonedry-bind<br/>bind_rigid + Blow & Binstock Inertia + Jacobi<br/>(M2 Seam: GVB / BoneHeat / CoR)"]
        SOLVE["bonedry-solve<br/>Müller (2020) XPBD (Loops, Pistons, Gears)<br/>Analytic 2-Bone + Buss-Kim SDLS + Null-Space"]
        MOTION["bonedry-motion<br/>explode / turntable / actuate / ik_track<br/>Holden R3 & SO(3) Springs (M2: Bollo / Overgrowth)"]
        LINT["bonedry-lint<br/>animsmith Hygiene + Savitzky-Golay LDLJ<br/>BVH + Rotational Conservative Advancement CCD"]
        RENDER["bonedry-render<br/>Zero-GPU 8-Frame 4x2 Contact-Sheet PNG<br/>Silhouettes + Bone Overlay + Red Collision Tint"]
        EXPORT["bonedry-export<br/>glTF 2.0 .glb Import/Export + ExportRegistry"]
    end

    subgraph Addons ["Modular Addons (addons/)"]
        ROBO["bonedry-robotics<br/>MuJoCo .mjcf + ROS 2 .urdf + Loss Report"]
        UE["bonedry-ue<br/>UE5 cm LH Z-up + Profile & Twist-Bone Hooks"]
    end

    CLI --> Core & Addons
    BIND --> CORE
    SOLVE --> CORE
    MOTION --> CORE & SOLVE
    LINT --> CORE & SOLVE
    RENDER --> CORE & LINT
    EXPORT --> CORE & LINT
    ROBO --> CORE & EXPORT & LINT
    UE --> CORE & EXPORT & LINT
```

---

## 2. Coordinate Systems & Conversion Matrix

| Domain / Format | Handedness | Up Axis | Length Units | Angle Units | Transform from BoneDry Internal |
|---|---|---|---|---|---|
| **BoneDry Internal IR** | Right-handed | **+Z** | meters | radians | Identity |
| **BoneDry-Pipe DSL** | Right-handed | **+Z** | meters (`units("m"\|"mm")`) | **degrees** | Angles × $\pi / 180$ at eval |
| **glTF 2.0 `.glb` (`forma` / Three.js / Godot)** | Right-handed | **+Y** | meters | radians | $(x, y, z) \mapsto (x, z, -y)$, $\mathbf{q}' = \mathbf{q}_{-90^\circ X}\mathbf{q}\mathbf{q}_{-90^\circ X}^{-1}$ ($\det = +1$) |
| **MuJoCo `.mjcf`** | Right-handed | **+Z** | meters | radians (`<compiler angle="radian"/>`) | 1:1 Identity |
| **ROS 2 `.urdf`** | Right-handed | **+Z** | meters | radians | 1:1 Identity (spanning tree + `export_loss_report.json`) |
| **Unreal Engine 5 (`bonedry-ue`)** | Left-handed | **+Z** | centimeters | degrees/radians | $(x, y, z) \mapsto (100x, -100y, 100z)$ + triangle winding flip |

---

## 3. BoneDry-Pipe DSL Reference (~500 Tokens)

Angles in `BoneDry-Pipe` are specified in **degrees** (matching `forma`); lengths default to **meters**.

```text
units("m")                                  // "m" (default) or "mm"

// 1. Assembly Sources (multi-part Forma .glb or inline watertight parts)
asm = load("robot_arm.glb")                 // loads named parts from Forma .glb
asm = assembly()
  | part_box("base", size=(0.3,0.3,0.1), at=(0,0,0.05), color=(0.35,0.4,0.46))
  | part_cyl("link1", r=0.04, h=0.4, axis=z, at=(0,0,0.30))
  | part_gear("g1", teeth=24, module=0.008, thickness=0.02, at=(0,0,0.15))

// 2. Rigging, Joints & Closed-Loop Constraints (MJCF-Superset)
rig = asm
  | rig_from_parts(root="base")
  | joint("shoulder", parent="base", child="upper", type="hinge",
          anchor=(0,0,0.10), axis=(0,1,0), range=(-90, 90), damping=0.5)
  | joint("elbow", parent="upper", child="forearm", type="hinge",
          anchor=(0,0,0.45), axis=(0,1,0), range=(0, 145))
  | joint("slide", parent="base", child="carriage", type="slider",
          anchor=(0,0,0.10), axis=(1,0,0), range=(0.0, 0.25))
  | joint("wrist_ball", parent="forearm", child="hand", type="ball",
          anchor=(0,0,0.75), swing=60, twist=(-45, 45))
  | loop_connect("pin_c", a="coupler", anchor_a=(0.3,0,0), b="rocker", anchor_b=(0,0,0.25))
  | piston("hyd", base="base", base_anchor=(0.15,0,0.05),
           target="upper", target_anchor=(0,0,0.25), stroke=(0.12, 0.38))
  | gear_couple("drive", master="g1_hinge", slave="g2_hinge", ratio=-2.0)
  | tendon("cable", via=["base:(0,0,0.1)", "upper:(0,0,0.3)"], stiffness=500)
  | contact_exclude("upper", "base")        // adjacent joints auto-excluded
  | auto_inertia(density=2700)              // Blow & Binstock exact mass/CoM/inertia

// 3. Procedural Motion, IK & Exact Springs
clip = animate(rig, duration=2.4, fps=60, loop=true)
  | actuate("shoulder", from=-45, to=45, ease="cubic", cyclic=true)
  | ik_track("forearm:(0,0,0.3)", path=[(0.35,0,0.2), (0.2,0.2,0.45), (0.35,0,0.2)],
             solver="sdls", posture_weight=0.05)
  | explode(axis="auto", factor=1.8, ease="smoothstep")
  | turntable(turns=1, axis=z)
  | smooth(mode="spring", halflife=0.06)    // Holden exact R3 & SO(3) spring
  | lint(swept_collision=true, ldlj=true, loop_closure=true)

// 4. Single-Turn Export (dispatched via core + addon ExportRegistry)
export(rig, clip, out=["strip_8f.png", "arm.glb", "arm.mjcf", "arm.urdf"])
```

### 3.1 GBNF Grammar (`bonedry spec --gbnf`)

```gbnf
root        ::= ws stmt*
stmt        ::= assign | expr_stmt
assign      ::= ident ws "=" ws pipe_expr nl
expr_stmt   ::= pipe_expr nl
pipe_expr   ::= call_expr (ws "|" ws call_expr)*
call_expr   ::= ident ws "(" ws arg_list? ws ")" | ident
arg_list    ::= arg (ws "," ws arg)* (ws ",")?
arg         ::= ident ws "=" ws value | value
value       ::= tuple | list | string | bool | num_expr | ident
tuple       ::= "(" ws value (ws "," ws value)+ ws ")"
list        ::= "[" ws (value (ws "," ws value)* (ws ",")?)? ws "]"
num_expr    ::= term (ws ("+" | "-") ws term)*
term        ::= factor (ws ("*" | "/") ws factor)*
factor      ::= "-" factor | "(" ws num_expr ws ")" | math_call | number | ident
math_call   ::= ("sin"|"cos"|"sqrt"|"abs"|"min"|"max") ws "(" ws num_expr (ws "," ws num_expr)* ws ")"
string      ::= "\"" [^"\\\n]* "\""
bool        ::= "true" | "false"
number      ::= [0-9]+ ("." [0-9]+)? ([eE] [+-]? [0-9]+)?
ident       ::= [a-zA-Z_] [a-zA-Z0-9_]*
ws          ::= ([ \t\r\n] | "//" [^\n]*)*
nl          ::= ([ \t]* ("\n" | ";") ws) | ws
```

---

## 4. MJCF-Superset IR Schema (`bonedry-core`)

- **`RigGraph`:**
  - `name: String`, `root: LinkId`, `links: Vec<Link>`, `joints: Vec<Joint>`, `equalities: Vec<EqualityConstraint>`, `pistons: Vec<PistonSpec>`, `tendons: Vec<TendonSpec>`, `actuators: Vec<ActuatorSpec>`, `contact_excludes: Vec<(LinkId, LinkId)>`.
- **`Link`:**
  - `id: LinkId`, `name: String`, `mesh: Option<Arc<TriMesh>>`, `rest_world: Transform`, `inertial: MassProperties`, `is_static: bool`, `tags: Vec<String>`, `skin: SkinBinding`.
  - `MassProperties`: `mass`, `volume`, `com_local: Vec3`, `inertia_com: Mat3` (symmetric $3\times 3$ in link frame about CoM), `diag_inertia: Vec3` (principal moments), `principal_quat: Quat` ($\det(R) = +1$), `max_radius_from_com: f64`, `watertight: bool`, `winding_inverted: bool`.
- **`Joint`:**
  - `id: JointId`, `name: String`, `parent: LinkId`, `child: LinkId`, `kind: JointKind` (`Fixed`, `Hinge`, `Slider`, `Ball`), `anchor_parent: Vec3`, `anchor_child: Vec3`, `axis_parent: Vec3`, `axis_child: Vec3`, `ref_parent: Vec3`, `ref_child: Vec3`, `range: Option<(f64, f64)>`, `damping: f64`, `armature: f64`, `max_torque: Option<f64>`, `is_loop_closure: bool`.
- **`EqualityConstraint`:**
  - `Connect { name, link_a, anchor_a, link_b, anchor_b, compliance }`
  - `Weld { name, link_a, anchor_a, link_b, anchor_b, rel_rot, compliance }`
  - `GearCouple { name, master_joint, slave_joint, ratio, phase_offset, compliance }`
- **`Clip`:**
  - `name: String`, `duration: f64`, `fps: f64`, `looped: bool`, `declared_speed_mps: Option<f64>`, `times: Vec<f64>`, `link_tracks: Vec<LinkTrack>`, `joint_tracks: Vec<JointTrack>`, `max_loop_residual_m: f64`, `peak_joint_torques: Vec<(String, f64)>`.
- **`TxStore` (O(1) CoW State):**
  - `SceneState { rig: Option<Arc<RigGraph>>, clips: Arc<BTreeMap<String, Arc<Clip>>>, parts: Arc<BTreeMap<String, Arc<TriMesh>>>, units_scale: f64 }`.
  - `TxStore` keeps `current: SceneState`, `undo_stack: Vec<SceneState>`, and `checkpoints: BTreeMap<String, SceneState>` — cloning is an $O(1)$ `Arc` bump!

---

## 5. Forma-Style Addon Architecture (`bonedry-core::addon`)

Every addon implements `BoneDryAddon` and registers capabilities into `AddonRegistry`:

```rust
pub trait BoneDryAddon: Send + Sync {
    fn manifest(&self) -> AddonManifest; // id, version, description, extensions, profiles
    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> { Vec::new() }
    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> { Vec::new() }
    fn lint_rules(&self) -> Vec<Box<dyn LintRuleAddon>> { Vec::new() }
}
```

- **`ExporterAddon`:** Claims file extensions (e.g., `[".mjcf", ".xml"]`, `[".urdf"]`, `[".ue.glb"]`) and returns `Vec<ExportArtifact>` (allowing `.urdf` to emit both `<name>.urdf` and `export_loss_report.json` atomically!).
- **`RigProfileAddon`:** Validates and adapts rigs for target engine conventions (UE5 Mannequin/Control Rig, future Godot `SkeletonProfileHumanoid`, Unity Avatar, `rootcause` botanical rig).
- **`LintRuleAddon`:** Injects domain-specific deterministic lint checks (e.g., robotics positive-definite inertia triangle inequality $I_x + I_y \ge I_z$, UE5 root-bone & morph-target version checks).

### Workspace Crate & Addon Map

| Crate | Path | Responsibility |
|---|---|---|
| `bonedry-core` | `crates/bonedry-core` | `f64` math + thin SVD, `TriMesh`, MJCF-superset `RigGraph`, `Clip`, `TxStore`, `BoneDry-Pipe` DSL/GBNF, addon traits |
| `bonedry-bind` | `crates/bonedry-bind` | `bind_rigid` + Blow & Binstock exact polyhedral inertia + 3×3 Jacobi diagonalization (+ M2 `SkinBinder` seam) |
| `bonedry-solve` | `crates/bonedry-solve` | Müller (2020) rigid-body XPBD (4-bar, gears, pistons, torque recovery) + Analytic 2-Bone & Buss-Kim SDLS IK + null-space |
| `bonedry-motion` | `crates/bonedry-motion` | `explode`, `turntable`, `actuate`, `ik_track` + Holden exact $\mathbb{R}^3$/$\mathbb{SO}(3)$ springs (+ M2 `Inertializer` / `StrideWheel` seam) |
| `bonedry-lint` | `crates/bonedry-lint` | `animsmith` hygiene, Savitzky-Golay `LDLJ`, loop seams, joint/loop limits, BVH + Rotational Conservative Advancement swept CCD |
| `bonedry-render` | `crates/bonedry-render` | Zero-GPU CPU Z-buffered rasterizer, silhouettes, bone overlays, red swept-collision tint, 8-frame 4×2 contact-sheet PNG |
| `bonedry-export` | `crates/bonedry-export` | Core glTF 2.0 `.glb` import/export (Z-up ↔ Y-up, hemisphere continuity) + `ExportRegistry` dispatch |
| `bonedry-robotics` | `addons/bonedry-robotics` | **Addon:** MuJoCo `.mjcf`, ROS 2 `.urdf` + `export_loss_report.json`, robotics inertia lint |
| `bonedry-usd` | `addons/bonedry-usd` | **Addon:** OpenUSD `.usda` (`UsdPhysics` + `mjcPhysics` for Isaac Lab/Newton + `UsdSkel`) |
| `bonedry-ue` | `addons/bonedry-ue` | **Addon:** UE5 `.ue.glb` & `.ue.usda` (cm `UsdSkel`), auto swing–twist baking, Quinn/Manny retarget map |
| `bonedry-godot` | `addons/bonedry-godot` | **Addon:** Godot 4 `.godot.glb` + native `SkeletonProfileHumanoid` `.bonemap.tres` |
| `bonedry-unity` | `addons/bonedry-unity` | **Addon:** Unity `.unity.glb` + `.unity_avatar.json` (`HumanBodyBones` + root-motion metadata, LH Y-up) |
| `bonedry-cli` | `crates/bonedry-cli` | Thin CLI (`spec`, `eval`, `inspect`, `addons`, `mcp`) composing core + feature-gated addons (`default = ["robotics", "usd", "ue", "godot", "unity"]`) |

---

## 6. 4-Tool MCP Contract (`bonedry mcp`)

Mirrors `forma-mcp` (< 1,000 tokens total tool schema) over stdio JSON-RPC 2.0:

1. **`eval(code, strict?, out?)`**: Runs `BoneDry-Pipe` against `TxStore`; rolls back atomically on error or `--strict` lint failure; optionally writes all `out` artifacts (`.png`, `.glb`, `.mjcf`, `.urdf`, `.ue.glb`) in the same turn; returns compact JSON diff (`links`, `joints`, `loops`, `total_mass_kg`, `clip_frames`, `max_loop_residual_m`, `exported`, and `lint` omitted completely when clean!).
2. **`inspect(target?)`**: Read-only snapshot of current rig links, exact CoM/principal inertias, joints/loops, clips, and enabled addons.
3. **`tx(action, tag?)`**: Instant O(1) CoW control — `checkpoint`, `rollback`, `undo`, `reset`.
4. **`export(out, rig?, clip?)`**: Emits one or more output paths through `ExportRegistry` without re-evaluating DSL.

---

## 7. Lossy URDF Contract (`export_loss_report.json`)

When `bonedry-robotics` exports `foo.urdf`, it spans the `RigGraph` with a breadth-first tree rooted at `rig.root` and emits `foo.export_loss_report.json` alongside it:

```json
{
  "source_rig": "four_bar",
  "target_format": "urdf",
  "lossless": false,
  "dropped_features": [
    {
      "kind": "closed_loop_constraint",
      "name": "pin_c",
      "links": ["coupler", "rocker"],
      "reason": "URDF enforces a strict kinematic tree and cannot represent closed-loop pin/weld constraints natively; use MuJoCo .mjcf or OpenUSD UsdPhysics for lossless closed loops."
    }
  ],
  "approximated_features": [
    {
      "kind": "gear_couple_as_mimic",
      "name": "drive",
      "detail": "Exported as URDF <mimic> tag (kinematic coupling only; MuJoCo compliance/armature omitted)."
    }
  ]
}
```

---

## 8. Milestone 2 & 3 Extension Seams

Without changing Milestone 1 public APIs:
- **`bonedry-bind::skin::SkinBinder`:** Drop in pure-Rust **Geodesic Voxel Binding** (26-connected Dijkstra on sparse non-exterior voxels + sub-voxel weight formula + glTF 4-influence pruning), **Bone Heat**, and **Le & Hodgins (2016) Optimized Centers of Rotation (CoR)** + **Swing–Twist Bone Baking** into `Link::skin: SkinBinding::Skinned { ... }`.
- **`bonedry-solve`:** Add `FabrikSolver` alongside `TwoBoneIk` and `SdlsIk`.
- **`bonedry-motion::locomotion`:** Add **Bollo (2017) quintic inertialization** and **Overgrowth surveyor-wheel stride-synced locomotion** driven by `Link::tags` (Spore-style morphology-independent semantic tags).
- **Future Addons:** `addons/bonedry-usd` (`.usda` `UsdSkel`/`UsdPhysics`/`mjcPhysics`), `addons/bonedry-godot` (`SkeletonProfileHumanoid`), `addons/bonedry-unity` (LH Y-up + root-motion bone), and `addons/bonedry-organic` (`rootcause` biomechanical bridge), plus WASM npm MCP bundle in Milestone 3.
