//! BoneDry ↔ PufferLib Bridge Addon (`bonedry-puffer`).
//!
//! Provides:
//! 1. High-throughput native C-ABI vectorized bipedal push-recovery balance env (`bonedry_puffer_vec_*`)
//!    stepping N parallel 3D foot-scrambling environments at ~3.9M raw steps/sec on CPU.
//! 2. Generic arbitrary-rig native C-ABI vectorized RL env (`bonedry_puffer_rig_*`) compiled from
//!    ANY BoneDry `RigGraph` (`RigRlSpec` JSON — Forma CAD arms, quadrupeds, mechanisms, etc.)
//!    with automatic obs/act spaces, exact FK, joint limits, and UCX/mesh obstacle clearance.
//! 3. `PufferEnvExporter` addon (`--format puffer` / `.puffer.py`) emitting a drop-in
//!    PufferLib-compatible Python environment wrapper for any BoneDry rig.

use bonedry_core::{
    AddonManifest, BoneDryAddon, ExportArtifact, ExportContext, ExportContext2D, ExporterAddon,
    RigGraph,
};
use bonedry_motion::{
    BalanceEnv, RigRl2DEnv, RigRl2DSpec, RigRlEnv, RigRlSpec, BALANCE_ACT_DIM, BALANCE_OBS_DIM,
};
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
use std::ffi::c_void;
use std::fmt::Write;

// =============================================================================
// 1. Specialized Bipedal Push-Recovery C-ABI (`bonedry_puffer_vec_*`)
// =============================================================================

pub struct VecBalanceEnv {
    envs: Vec<BalanceEnv>,
    next_seed: u64,
    shove_scale: f64,
}

impl VecBalanceEnv {
    pub fn new(num_envs: usize, base_seed: u64, shove_scale: f64) -> Self {
        let mut envs = Vec::with_capacity(num_envs);
        for i in 0..num_envs {
            envs.push(BalanceEnv::new(
                base_seed.wrapping_add(i as u64 * 7919 + 1),
                shove_scale,
            ));
        }
        Self {
            envs,
            next_seed: base_seed.wrapping_add((num_envs as u64 + 1) * 7919),
            shove_scale,
        }
    }

    pub fn reset_all(&mut self, obs_out: &mut [f32]) {
        for (i, env) in self.envs.iter_mut().enumerate() {
            let s = self.next_seed;
            self.next_seed = self.next_seed.wrapping_add(104729);
            env.shove_scale = self.shove_scale;
            env.reset(s, None);
            let o = env.observe();
            let off = i * BALANCE_OBS_DIM;
            for k in 0..BALANCE_OBS_DIM {
                obs_out[off + k] = o[k] as f32;
            }
        }
    }

    pub fn step_all(
        &mut self,
        actions: &[f32],
        obs_out: &mut [f32],
        rew_out: &mut [f32],
        done_out: &mut [u8],
        fell_out: &mut [u8],
        steps_out: &mut [i32],
        hits_out: &mut [i32],
    ) {
        let mut act_f64 = [0.0f64; BALANCE_ACT_DIM];
        for (i, env) in self.envs.iter_mut().enumerate() {
            let aoff = i * BALANCE_ACT_DIM;
            for k in 0..BALANCE_ACT_DIM {
                act_f64[k] = actions[aoff + k] as f64;
            }
            let (rew, done) = env.step(&act_f64);
            rew_out[i] = rew as f32;
            done_out[i] = if done { 1 } else { 0 };
            fell_out[i] = if env.fell { 1 } else { 0 };
            steps_out[i] = env.steps_taken as i32;
            hits_out[i] = env.hits_taken as i32;

            if done {
                let s = self.next_seed;
                self.next_seed = self.next_seed.wrapping_add(104729);
                let jitter = 0.70 + 0.55 * (((s >> 17) & 0x3FF) as f64 / 1023.0);
                env.shove_scale = (self.shove_scale * jitter).clamp(0.35, 1.15);
                env.reset(s, None);
            }
            let o = env.observe();
            let ooff = i * BALANCE_OBS_DIM;
            for k in 0..BALANCE_OBS_DIM {
                obs_out[ooff + k] = o[k] as f32;
            }
        }
    }
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub extern "C" fn bonedry_puffer_obs_dim() -> i32 {
    BALANCE_OBS_DIM as i32
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub extern "C" fn bonedry_puffer_act_dim() -> i32 {
    BALANCE_ACT_DIM as i32
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub extern "C" fn bonedry_puffer_vec_new(
    num_envs: i32,
    base_seed: u64,
    shove_scale: f32,
) -> *mut c_void {
    let n = num_envs.max(1) as usize;
    let boxed = Box::new(VecBalanceEnv::new(n, base_seed, shove_scale as f64));
    Box::into_raw(boxed) as *mut c_void
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_vec_free(ptr: *mut c_void) {
    if !ptr.is_null() {
        drop(Box::from_raw(ptr as *mut VecBalanceEnv));
    }
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_vec_reset(ptr: *mut c_void, obs_out: *mut f32) {
    if ptr.is_null() || obs_out.is_null() {
        return;
    }
    let vec_env = &mut *(ptr as *mut VecBalanceEnv);
    let n = vec_env.envs.len();
    let slice = std::slice::from_raw_parts_mut(obs_out, n * BALANCE_OBS_DIM);
    vec_env.reset_all(slice);
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_vec_step(
    ptr: *mut c_void,
    actions_in: *const f32,
    obs_out: *mut f32,
    rew_out: *mut f32,
    done_out: *mut u8,
    fell_out: *mut u8,
    steps_out: *mut i32,
    hits_out: *mut i32,
) {
    if ptr.is_null() {
        return;
    }
    let vec_env = &mut *(ptr as *mut VecBalanceEnv);
    let n = vec_env.envs.len();
    let acts = std::slice::from_raw_parts(actions_in, n * BALANCE_ACT_DIM);
    let obs = std::slice::from_raw_parts_mut(obs_out, n * BALANCE_OBS_DIM);
    let rews = std::slice::from_raw_parts_mut(rew_out, n);
    let dones = std::slice::from_raw_parts_mut(done_out, n);
    let fells = std::slice::from_raw_parts_mut(fell_out, n);
    let steps = std::slice::from_raw_parts_mut(steps_out, n);
    let hits = std::slice::from_raw_parts_mut(hits_out, n);
    vec_env.step_all(acts, obs, rews, dones, fells, steps, hits);
}

// =============================================================================
// 2. Generic Arbitrary-Rig Vectorized C-ABI (`bonedry_puffer_rig_*`)
// =============================================================================

pub struct VecRigEnv {
    envs: Vec<RigRlEnv>,
    obs_dim: usize,
    act_dim: usize,
    next_seed: u64,
    obs_scratch: Vec<f64>,
    act_scratch: Vec<f64>,
}

impl VecRigEnv {
    pub fn new(spec: RigRlSpec, num_envs: usize, base_seed: u64) -> Self {
        let obs_dim = spec.obs_dim();
        let act_dim = spec.act_dim();
        let mut envs = Vec::with_capacity(num_envs);
        for i in 0..num_envs {
            envs.push(RigRlEnv::new(
                spec.clone(),
                base_seed.wrapping_add(i as u64 * 7919 + 1),
            ));
        }
        Self {
            envs,
            obs_dim,
            act_dim,
            next_seed: base_seed.wrapping_add((num_envs as u64 + 1) * 7919),
            obs_scratch: vec![0.0; obs_dim],
            act_scratch: vec![0.0; act_dim],
        }
    }

    pub fn reset_all(&mut self, obs_out: &mut [f32]) {
        for (i, env) in self.envs.iter_mut().enumerate() {
            let s = self.next_seed;
            self.next_seed = self.next_seed.wrapping_add(104729);
            env.reset(s, None, None, None);
            env.observe_into(&mut self.obs_scratch);
            let off = i * self.obs_dim;
            for k in 0..self.obs_dim {
                obs_out[off + k] = self.obs_scratch[k] as f32;
            }
        }
    }

    pub fn step_all(
        &mut self,
        actions: &[f32],
        obs_out: &mut [f32],
        rew_out: &mut [f32],
        done_out: &mut [u8],
        success_out: &mut [u8],
        dist_out: &mut [f32],
        clearance_out: &mut [f32],
    ) {
        for (i, env) in self.envs.iter_mut().enumerate() {
            let aoff = i * self.act_dim;
            for k in 0..self.act_dim {
                self.act_scratch[k] = actions[aoff + k] as f64;
            }
            let (rew, done) = env.step(&self.act_scratch);
            rew_out[i] = rew as f32;
            done_out[i] = if done { 1 } else { 0 };
            success_out[i] = if env.reached && env.collision_steps == 0 { 1 } else { 0 };
            dist_out[i] = env.prev_dist as f32;
            clearance_out[i] = env.min_clearance as f32;

            if done {
                let s = self.next_seed;
                self.next_seed = self.next_seed.wrapping_add(104729);
                env.reset(s, None, None, None);
            }
            env.observe_into(&mut self.obs_scratch);
            let ooff = i * self.obs_dim;
            for k in 0..self.obs_dim {
                obs_out[ooff + k] = self.obs_scratch[k] as f32;
            }
        }
    }
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig_new(
    spec_json_ptr: *const u8,
    spec_json_len: usize,
    num_envs: i32,
    base_seed: u64,
) -> *mut c_void {
    if spec_json_ptr.is_null() || spec_json_len == 0 {
        return std::ptr::null_mut();
    }
    let slice = std::slice::from_raw_parts(spec_json_ptr, spec_json_len);
    let Ok(s) = std::str::from_utf8(slice) else {
        return std::ptr::null_mut();
    };
    let Ok(spec) = RigRlSpec::from_json_str(s) else {
        return std::ptr::null_mut();
    };
    let n = num_envs.max(1) as usize;
    let boxed = Box::new(VecRigEnv::new(spec, n, base_seed));
    Box::into_raw(boxed) as *mut c_void
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig_obs_dim(ptr: *const c_void) -> i32 {
    if ptr.is_null() {
        return 0;
    }
    (*(ptr as *const VecRigEnv)).obs_dim as i32
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig_act_dim(ptr: *const c_void) -> i32 {
    if ptr.is_null() {
        return 0;
    }
    (*(ptr as *const VecRigEnv)).act_dim as i32
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig_free(ptr: *mut c_void) {
    if !ptr.is_null() {
        drop(Box::from_raw(ptr as *mut VecRigEnv));
    }
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig_reset(ptr: *mut c_void, obs_out: *mut f32) {
    if ptr.is_null() || obs_out.is_null() {
        return;
    }
    let vec_env = &mut *(ptr as *mut VecRigEnv);
    let n = vec_env.envs.len();
    let od = vec_env.obs_dim;
    let slice = std::slice::from_raw_parts_mut(obs_out, n * od);
    vec_env.reset_all(slice);
}

#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig_step(
    ptr: *mut c_void,
    actions_in: *const f32,
    obs_out: *mut f32,
    rew_out: *mut f32,
    done_out: *mut u8,
    success_out: *mut u8,
    dist_out: *mut f32,
    clearance_out: *mut f32,
) {
    if ptr.is_null() {
        return;
    }
    let vec_env = &mut *(ptr as *mut VecRigEnv);
    let n = vec_env.envs.len();
    let od = vec_env.obs_dim;
    let ad = vec_env.act_dim;
    let acts = std::slice::from_raw_parts(actions_in, n * ad);
    let obs = std::slice::from_raw_parts_mut(obs_out, n * od);
    let rews = std::slice::from_raw_parts_mut(rew_out, n);
    let dones = std::slice::from_raw_parts_mut(done_out, n);
    let succs = std::slice::from_raw_parts_mut(success_out, n);
    let dists = std::slice::from_raw_parts_mut(dist_out, n);
    let clrs = std::slice::from_raw_parts_mut(clearance_out, n);
    vec_env.step_all(acts, obs, rews, dones, succs, dists, clrs);
}

// =============================================================================
// 3. BoneDry ExporterAddon (`--format puffer` / `*.puffer.py`)
// =============================================================================

pub struct PufferEnvExporter;

fn is_humanoid_balance_rig(rig: &RigGraph) -> bool {
    rig.link_id("pelvis").is_some()
        && rig.link_id("torso").is_some()
        && rig.link_id("foot_L").is_some()
        && rig.link_id("foot_R").is_some()
}

pub fn emit_puffer_env_py(rig_name: &str, link_count: usize, joint_count: usize) -> String {
    let mut s = String::with_capacity(2048);
    let _ = writeln!(s, "# Auto-generated by BoneDry (`bonedry-puffer` addon) for rig `{rig_name}`");
    let _ = writeln!(s, "# Links: {link_count}, Joints: {joint_count} | Obs: {BALANCE_OBS_DIM}, Act: {BALANCE_ACT_DIM}");
    let _ = writeln!(s, "import ctypes, os, platform");
    let _ = writeln!(s, "from pathlib import Path");
    let _ = writeln!(s, "import numpy as np\n");
    let _ = writeln!(s, "try:");
    let _ = writeln!(s, "    import gymnasium as gym");
    let _ = writeln!(s, "    import pufferlib");
    let _ = writeln!(s, "    _BaseEnv = pufferlib.PufferEnv");
    let _ = writeln!(s, "except Exception:");
    let _ = writeln!(s, "    gym = None");
    let _ = writeln!(s, "    _BaseEnv = object\n");
    let _ = writeln!(s, "def _find_lib_path(lib_path=None):");
    let _ = writeln!(s, "    if lib_path: return Path(lib_path)");
    let _ = writeln!(s, "    env_p = os.environ.get('BONEDRY_PUFFER_LIB')");
    let _ = writeln!(s, "    if env_p: return Path(env_p)");
    let _ = writeln!(s, "    ext = 'dylib' if platform.system() == 'Darwin' else ('dll' if platform.system() == 'Windows' else 'so')");
    let _ = writeln!(s, "    name = f'libbonedry_puffer.{{ext}}'");
    let _ = writeln!(s, "    candidates = [Path('target/release') / name, Path(__file__).resolve().parent / name]");
    let _ = writeln!(s, "    sr = os.environ.get('STACK_REPOS')");
    let _ = writeln!(s, "    if sr: candidates.append(Path(sr) / 'bonedry/target/release' / name)");
    let _ = writeln!(s, "    for c in candidates:");
    let _ = writeln!(s, "        if c.is_file(): return c");
    let _ = writeln!(s, "    return candidates[0]\n");
    let _ = writeln!(s, "def _load_lib(lib_path=None):");
    let _ = writeln!(s, "    lib = ctypes.CDLL(str(_find_lib_path(lib_path)))");
    let _ = writeln!(s, "    lib.bonedry_puffer_vec_new.argtypes = [ctypes.c_int, ctypes.c_uint64, ctypes.c_float]");
    let _ = writeln!(s, "    lib.bonedry_puffer_vec_new.restype = ctypes.c_void_p");
    let _ = writeln!(s, "    lib.bonedry_puffer_vec_free.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_vec_reset.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]");
    let _ = writeln!(s, "    lib.bonedry_puffer_vec_step.argtypes = [");
    let _ = writeln!(s, "        ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),");
    let _ = writeln!(s, "        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8),");
    let _ = writeln!(s, "        ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_int32)]");
    let _ = writeln!(s, "    return lib\n");
    let _ = writeln!(s, "class BoneDryBalancePufferEnv(_BaseEnv):");
    let _ = writeln!(s, "    def __init__(self, num_envs=64, seed=42, shove_scale=0.65, lib_path=None, buf=None):");
    let _ = writeln!(s, "        self.num_agents = int(num_envs)");
    let _ = writeln!(s, "        self.obs_dim, self.act_dim = {BALANCE_OBS_DIM}, {BALANCE_ACT_DIM}");
    let _ = writeln!(s, "        if gym is not None:");
    let _ = writeln!(s, "            self.single_observation_space = gym.spaces.Box(-10.0, 10.0, ({BALANCE_OBS_DIM},), dtype=np.float32)");
    let _ = writeln!(s, "            self.single_action_space = gym.spaces.Box(-1.0, 1.0, ({BALANCE_ACT_DIM},), dtype=np.float32)");
    let _ = writeln!(s, "        if _BaseEnv is not object:");
    let _ = writeln!(s, "            super().__init__(buf)");
    let _ = writeln!(s, "        self._lib = _load_lib(lib_path)");
    let _ = writeln!(s, "        self._ptr = self._lib.bonedry_puffer_vec_new(self.num_agents, int(seed), float(shove_scale))");
    let _ = writeln!(s, "        self.observations = np.zeros((self.num_agents, self.obs_dim), dtype=np.float32)");
    let _ = writeln!(s, "        self.rewards = np.zeros(self.num_agents, dtype=np.float32)");
    let _ = writeln!(s, "        self.terminals = np.zeros(self.num_agents, dtype=np.uint8)");
    let _ = writeln!(s, "        self.truncations = np.zeros(self.num_agents, dtype=np.uint8)");
    let _ = writeln!(s, "        self.fells = np.zeros(self.num_agents, dtype=np.uint8)");
    let _ = writeln!(s, "        self.steps = np.zeros(self.num_agents, dtype=np.int32)");
    let _ = writeln!(s, "        self.hits = np.zeros(self.num_agents, dtype=np.int32)\n");
    let _ = writeln!(s, "    def reset(self, seed=None):");
    let _ = writeln!(s, "        self._lib.bonedry_puffer_vec_reset(self._ptr, self.observations.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))");
    let _ = writeln!(s, "        return self.observations, []\n");
    let _ = writeln!(s, "    def step(self, actions):");
    let _ = writeln!(s, "        act = np.ascontiguousarray(actions, dtype=np.float32)");
    let _ = writeln!(s, "        self._lib.bonedry_puffer_vec_step(");
    let _ = writeln!(s, "            self._ptr, act.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.observations.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.rewards.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.terminals.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)),");
    let _ = writeln!(s, "            self.fells.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)),");
    let _ = writeln!(s, "            self.steps.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),");
    let _ = writeln!(s, "            self.hits.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),");
    let _ = writeln!(s, "        )");
    let _ = writeln!(s, "        return self.observations, self.rewards, self.terminals, self.truncations, []\n");
    let _ = writeln!(s, "    def close(self):");
    let _ = writeln!(s, "        if getattr(self, '_ptr', None):");
    let _ = writeln!(s, "            self._lib.bonedry_puffer_vec_free(self._ptr)");
    let _ = writeln!(s, "            self._ptr = None");
    s
}

/// Emit a self-contained PufferLib Python environment wrapper for **any** arbitrary BoneDry rig.
/// Embeds the exact compiled `RIG_SPEC_JSON` so no external sidecar files are required.
pub fn emit_generic_rig_puffer_py(spec: &RigRlSpec) -> Result<String, String> {
    let spec_json = spec.to_json_string()?;
    let obs_dim = spec.obs_dim();
    let act_dim = spec.act_dim();
    let ee_name = &spec.links[spec.ee_link].name;
    let mut s = String::with_capacity(spec_json.len() + 3072);
    let _ = writeln!(s, "# Auto-generated by BoneDry (`bonedry-puffer` generic rig RL addon) for rig `{}`", spec.rig_name);
    let _ = writeln!(
        s,
        "# DOFs: {} {:?} | End-Effector: `{}` | Obstacles: {} | Obs: {}, Act: {}",
        act_dim, spec.actuated_joints, ee_name, spec.obstacle_links.len(), obs_dim, act_dim
    );
    let _ = writeln!(s, "import ctypes, json, os, platform");
    let _ = writeln!(s, "from pathlib import Path");
    let _ = writeln!(s, "import numpy as np\n");
    let _ = writeln!(s, "try:");
    let _ = writeln!(s, "    import gymnasium as gym");
    let _ = writeln!(s, "    import pufferlib");
    let _ = writeln!(s, "    _BaseEnv = pufferlib.PufferEnv");
    let _ = writeln!(s, "except Exception:");
    let _ = writeln!(s, "    gym = None");
    let _ = writeln!(s, "    _BaseEnv = object\n");
    let _ = writeln!(s, "RIG_SPEC_JSON = r'''{spec_json}'''\n");
    let _ = writeln!(s, "def _find_lib_path(lib_path=None):");
    let _ = writeln!(s, "    if lib_path: return Path(lib_path)");
    let _ = writeln!(s, "    env_p = os.environ.get('BONEDRY_PUFFER_LIB')");
    let _ = writeln!(s, "    if env_p: return Path(env_p)");
    let _ = writeln!(s, "    ext = 'dylib' if platform.system() == 'Darwin' else ('dll' if platform.system() == 'Windows' else 'so')");
    let _ = writeln!(s, "    name = f'libbonedry_puffer.{{ext}}'");
    let _ = writeln!(s, "    candidates = [Path('target/release') / name, Path(__file__).resolve().parent / name]");
    let _ = writeln!(s, "    sr = os.environ.get('STACK_REPOS')");
    let _ = writeln!(s, "    if sr: candidates.append(Path(sr) / 'bonedry/target/release' / name)");
    let _ = writeln!(s, "    for c in candidates:");
    let _ = writeln!(s, "        if c.is_file(): return c");
    let _ = writeln!(s, "    return candidates[0]\n");
    let _ = writeln!(s, "def _load_rig_lib(lib_path=None):");
    let _ = writeln!(s, "    lib = ctypes.CDLL(str(_find_lib_path(lib_path)))");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_new.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_int, ctypes.c_uint64]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_new.restype = ctypes.c_void_p");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_obs_dim.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_obs_dim.restype = ctypes.c_int");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_act_dim.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_act_dim.restype = ctypes.c_int");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_free.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_reset.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig_step.argtypes = [");
    let _ = writeln!(s, "        ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),");
    let _ = writeln!(s, "        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8),");
    let _ = writeln!(s, "        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]");
    let _ = writeln!(s, "    return lib\n");
    let _ = writeln!(s, "class BoneDryRigPufferEnv(_BaseEnv):");
    let _ = writeln!(s, "    def __init__(self, num_envs=128, seed=42, task=None, lib_path=None, buf=None):");
    let _ = writeln!(s, "        self.num_agents = int(num_envs)");
    let _ = writeln!(s, "        spec_dict = json.loads(RIG_SPEC_JSON)");
    let _ = writeln!(s, "        if task is not None: spec_dict['task'] = str(task)");
    let _ = writeln!(s, "        self.spec = spec_dict");
    let _ = writeln!(s, "        spec_bytes = json.dumps(spec_dict).encode('utf-8')");
    let _ = writeln!(s, "        self._lib = _load_rig_lib(lib_path)");
    let _ = writeln!(s, "        self._ptr = self._lib.bonedry_puffer_rig_new(spec_bytes, len(spec_bytes), self.num_agents, int(seed))");
    let _ = writeln!(s, "        if not self._ptr: raise RuntimeError('bonedry_puffer_rig_new failed')");
    let _ = writeln!(s, "        self.obs_dim = int(self._lib.bonedry_puffer_rig_obs_dim(self._ptr))");
    let _ = writeln!(s, "        self.act_dim = int(self._lib.bonedry_puffer_rig_act_dim(self._ptr))");
    let _ = writeln!(s, "        if gym is not None:");
    let _ = writeln!(s, "            self.single_observation_space = gym.spaces.Box(-10.0, 10.0, (self.obs_dim,), dtype=np.float32)");
    let _ = writeln!(s, "            self.single_action_space = gym.spaces.Box(-1.0, 1.0, (self.act_dim,), dtype=np.float32)");
    let _ = writeln!(s, "        if _BaseEnv is not object:");
    let _ = writeln!(s, "            super().__init__(buf)");
    let _ = writeln!(s, "        self.observations = np.zeros((self.num_agents, self.obs_dim), dtype=np.float32)");
    let _ = writeln!(s, "        self.rewards = np.zeros(self.num_agents, dtype=np.float32)");
    let _ = writeln!(s, "        self.terminals = np.zeros(self.num_agents, dtype=np.uint8)");
    let _ = writeln!(s, "        self.truncations = np.zeros(self.num_agents, dtype=np.uint8)");
    let _ = writeln!(s, "        self.successes = np.zeros(self.num_agents, dtype=np.uint8)");
    let _ = writeln!(s, "        self.distances = np.zeros(self.num_agents, dtype=np.float32)");
    let _ = writeln!(s, "        self.clearances = np.zeros(self.num_agents, dtype=np.float32)\n");
    let _ = writeln!(s, "    def reset(self, seed=None):");
    let _ = writeln!(s, "        self._lib.bonedry_puffer_rig_reset(self._ptr, self.observations.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))");
    let _ = writeln!(s, "        return self.observations, []\n");
    let _ = writeln!(s, "    def step(self, actions):");
    let _ = writeln!(s, "        act = np.ascontiguousarray(actions, dtype=np.float32)");
    let _ = writeln!(s, "        self._lib.bonedry_puffer_rig_step(");
    let _ = writeln!(s, "            self._ptr, act.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.observations.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.rewards.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.terminals.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)),");
    let _ = writeln!(s, "            self.successes.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)),");
    let _ = writeln!(s, "            self.distances.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "            self.clearances.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),");
    let _ = writeln!(s, "        )");
    let _ = writeln!(s, "        return self.observations, self.rewards, self.terminals, self.truncations, []\n");
    let _ = writeln!(s, "    def close(self):");
    let _ = writeln!(s, "        if getattr(self, '_ptr', None):");
    let _ = writeln!(s, "            self._lib.bonedry_puffer_rig_free(self._ptr)");
    let _ = writeln!(s, "            self._ptr = None");
    Ok(s)
}

impl ExporterAddon for PufferEnvExporter {
    fn id(&self) -> &str {
        "bonedry-puffer"
    }
    fn extensions(&self) -> &[&str] {
        &[".puffer.py", ".puffer"]
    }
    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let mut out_path = ctx.requested_path.clone();
        if !out_path.to_string_lossy().ends_with(".puffer.py") {
            out_path.set_extension("puffer.py");
        }
        let py = if is_humanoid_balance_rig(ctx.rig) {
            emit_puffer_env_py(&ctx.rig.name, ctx.rig.links.len(), ctx.rig.joints.len())
        } else if let Ok(spec) = RigRlSpec::from_rig(ctx.rig, None, Some("reach")) {
            emit_generic_rig_puffer_py(&spec)?
        } else {
            emit_puffer_env_py(&ctx.rig.name, ctx.rig.links.len(), ctx.rig.joints.len())
        };
        Ok(vec![ExportArtifact {
            path: out_path,
            mime: "text/x-python".to_string(),
            bytes: py.into_bytes(),
        }])
    }

    fn extensions_2d(&self) -> &[&str] {
        &[".puffer2d.py", ".puffer.py"]
    }

    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let spec = RigRl2DSpec::from_rig(ctx.rig, None);
        let py = emit_rig2d_puffer_py(&spec)?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            mime: "text/x-python".to_string(),
            bytes: py.into_bytes(),
        }])
    }
}

/// Vectorized pure-Rust 2D arbitrary-rig RL environment backed by `RigRl2DEnv` (5-10M+ SPS).
pub struct VecRig2DEnv {
    envs: Vec<RigRl2DEnv>,
    obs_dim: usize,
    act_dim: usize,
    next_seed: u64,
}

impl VecRig2DEnv {
    #[must_use]
    pub fn new(spec: RigRl2DSpec, num_envs: usize, base_seed: u64) -> Self {
        let obs_dim = spec.obs_dim();
        let act_dim = spec.act_dim();
        let envs = (0..num_envs.max(1))
            .map(|i| RigRl2DEnv::new(spec.clone(), base_seed.wrapping_add(i as u64 * 7919 + 1)))
            .collect();
        Self {
            envs,
            obs_dim,
            act_dim,
            next_seed: base_seed.wrapping_add(num_envs as u64 * 7919 + 97),
        }
    }

    pub fn reset_all(&mut self, obs_out: &mut [f32]) {
        for (i, env) in self.envs.iter_mut().enumerate() {
            let s = self.next_seed;
            self.next_seed = self.next_seed.wrapping_add(104_729);
            env.reset(s, None);
            let off = i * self.obs_dim;
            env.write_obs(&mut obs_out[off..off + self.obs_dim]);
        }
    }

    pub fn step_all(
        &mut self,
        actions: &[f32],
        obs_out: &mut [f32],
        rewards_out: &mut [f32],
        terminals_out: &mut [u8],
    ) {
        for (i, env) in self.envs.iter_mut().enumerate() {
            let a_off = i * self.act_dim;
            let (rew, done) = env.step(&actions[a_off..a_off + self.act_dim]);
            rewards_out[i] = rew;
            terminals_out[i] = u8::from(done);
            if done {
                let s = self.next_seed;
                self.next_seed = self.next_seed.wrapping_add(104_729);
                env.reset(s, None);
            }
            let o_off = i * self.obs_dim;
            env.write_obs(&mut obs_out[o_off..o_off + self.obs_dim]);
        }
    }
}

/// # Safety
/// `spec_json_ptr` must point to `spec_json_len` valid UTF-8 bytes of a serialized `RigRl2DSpec`.
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig2d_new(
    spec_json_ptr: *const u8,
    spec_json_len: usize,
    num_envs: usize,
    seed: u64,
) -> *mut c_void {
    if spec_json_ptr.is_null() || spec_json_len == 0 {
        return std::ptr::null_mut();
    }
    // SAFETY: Caller guarantees valid UTF-8 slice for `spec_json_len` bytes.
    let bytes = std::slice::from_raw_parts(spec_json_ptr, spec_json_len);
    let Ok(text) = std::str::from_utf8(bytes) else {
        return std::ptr::null_mut();
    };
    let Ok(spec) = serde_json::from_str::<RigRl2DSpec>(text) else {
        return std::ptr::null_mut();
    };
    Box::into_raw(Box::new(VecRig2DEnv::new(spec, num_envs, seed))).cast::<c_void>()
}

/// # Safety
/// `ptr` must be a valid pointer returned by `bonedry_puffer_rig2d_new`.
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig2d_free(ptr: *mut c_void) {
    if !ptr.is_null() {
        // SAFETY: Reclaims Box allocated in `bonedry_puffer_rig2d_new`.
        let _ = Box::from_raw(ptr.cast::<VecRig2DEnv>());
    }
}

/// # Safety
/// `ptr` must be a valid pointer returned by `bonedry_puffer_rig2d_new`.
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig2d_obs_dim(ptr: *const c_void) -> usize {
    if ptr.is_null() { return 0; }
    // SAFETY: Pointer valid per contract.
    (&*ptr.cast::<VecRig2DEnv>()).obs_dim
}

/// # Safety
/// `ptr` must be a valid pointer returned by `bonedry_puffer_rig2d_new`.
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig2d_act_dim(ptr: *const c_void) -> usize {
    if ptr.is_null() { return 0; }
    // SAFETY: Pointer valid per contract.
    (&*ptr.cast::<VecRig2DEnv>()).act_dim
}

/// # Safety
/// `ptr` and `obs_out` must be valid for `num_envs * obs_dim` floats.
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig2d_reset(ptr: *mut c_void, obs_out: *mut f32) {
    if ptr.is_null() || obs_out.is_null() { return; }
    // SAFETY: Caller supplies properly sized buffers.
    let env = &mut *ptr.cast::<VecRig2DEnv>();
    let n = env.envs.len() * env.obs_dim;
    env.reset_all(std::slice::from_raw_parts_mut(obs_out, n));
}

/// # Safety
/// `ptr` and output slices must be valid for `num_envs` agents.
#[cfg(all(feature = "capi", not(target_arch = "wasm32")))]
#[no_mangle]
pub unsafe extern "C" fn bonedry_puffer_rig2d_step(
    ptr: *mut c_void,
    actions: *const f32,
    obs_out: *mut f32,
    rewards_out: *mut f32,
    terminals_out: *mut u8,
) {
    if ptr.is_null() || actions.is_null() || obs_out.is_null() || rewards_out.is_null() || terminals_out.is_null() {
        return;
    }
    // SAFETY: Caller supplies properly sized buffers.
    let env = &mut *ptr.cast::<VecRig2DEnv>();
    let n_envs = env.envs.len();
    let act_slice = std::slice::from_raw_parts(actions, n_envs * env.act_dim);
    let obs_slice = std::slice::from_raw_parts_mut(obs_out, n_envs * env.obs_dim);
    let rew_slice = std::slice::from_raw_parts_mut(rewards_out, n_envs);
    let term_slice = std::slice::from_raw_parts_mut(terminals_out, n_envs);
    env.step_all(act_slice, obs_slice, rew_slice, term_slice);
}

pub fn emit_rig2d_puffer_py(spec: &RigRl2DSpec) -> Result<String, String> {
    let spec_json = serde_json::to_string(spec).map_err(|e| e.to_string())?;
    let mut s = String::with_capacity(2048);
    let _ = writeln!(s, "# Auto-generated by BoneDry 2D PufferLib Addon");
    let _ = writeln!(s, "import ctypes, json, os, platform, numpy as np\n");
    let _ = writeln!(s, "RIG2D_SPEC_JSON = r'''{spec_json}'''\n");
    let _ = writeln!(s, "def _load_lib(lib_path=None):");
    let _ = writeln!(s, "    ext = 'dylib' if platform.system() == 'Darwin' else ('dll' if platform.system() == 'Windows' else 'so')");
    let _ = writeln!(s, "    fname = f'libbonedry_puffer.{{ext}}'");
    let _ = writeln!(s, "    candidates = [lib_path, os.environ.get('BONEDRY_PUFFER_LIB'), os.path.join(os.path.dirname(os.path.abspath(__file__)), fname), os.path.join(os.getcwd(), 'target', 'release', fname), os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'target', 'release', fname)]");
    let _ = writeln!(s, "    path = next((p for p in candidates if p and os.path.exists(p)), None)");
    let _ = writeln!(s, "    if not path: raise FileNotFoundError(f'Could not find {{fname}}; run `cargo build --release -p bonedry-puffer`')");
    let _ = writeln!(s, "    lib = ctypes.CDLL(path)");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_new.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_size_t, ctypes.c_uint64]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_new.restype = ctypes.c_void_p");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_free.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_obs_dim.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_obs_dim.restype = ctypes.c_size_t");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_act_dim.argtypes = [ctypes.c_void_p]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_act_dim.restype = ctypes.c_size_t");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_reset.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]");
    let _ = writeln!(s, "    lib.bonedry_puffer_rig2d_step.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_uint8)]");
    let _ = writeln!(s, "    return lib\n");
    let _ = writeln!(s, "class BoneDry2DPufferEnv:");
    let _ = writeln!(s, "    def __init__(self, num_envs=128, seed=42, lib_path=None):");
    let _ = writeln!(s, "        self.num_agents = int(num_envs)");
    let _ = writeln!(s, "        self._lib = _load_lib(lib_path)");
    let _ = writeln!(s, "        raw = RIG2D_SPEC_JSON.encode('utf-8')");
    let _ = writeln!(s, "        self._ptr = self._lib.bonedry_puffer_rig2d_new(raw, len(raw), self.num_agents, int(seed))");
    let _ = writeln!(s, "        self.obs_dim = int(self._lib.bonedry_puffer_rig2d_obs_dim(self._ptr))");
    let _ = writeln!(s, "        self.act_dim = int(self._lib.bonedry_puffer_rig2d_act_dim(self._ptr))");
    let _ = writeln!(s, "        self.observations = np.zeros((self.num_agents, self.obs_dim), dtype=np.float32)");
    let _ = writeln!(s, "        self.rewards = np.zeros(self.num_agents, dtype=np.float32)");
    let _ = writeln!(s, "        self.terminals = np.zeros(self.num_agents, dtype=np.uint8)\n");
    let _ = writeln!(s, "    def reset(self):");
    let _ = writeln!(s, "        self._lib.bonedry_puffer_rig2d_reset(self._ptr, self.observations.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))");
    let _ = writeln!(s, "        return self.observations\n");
    let _ = writeln!(s, "    def step(self, actions):");
    let _ = writeln!(s, "        act = np.ascontiguousarray(actions, dtype=np.float32)");
    let _ = writeln!(s, "        self._lib.bonedry_puffer_rig2d_step(self._ptr, act.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), self.observations.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), self.rewards.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), self.terminals.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))");
    let _ = writeln!(s, "        return self.observations, self.rewards, self.terminals\n");
    let _ = writeln!(s, "    def close(self):");
    let _ = writeln!(s, "        if getattr(self, '_ptr', None):");
    let _ = writeln!(s, "            self._lib.bonedry_puffer_rig2d_free(self._ptr)");
    let _ = writeln!(s, "            self._ptr = None");
    Ok(s)
}

pub struct PufferAddon;

impl BoneDryAddon for PufferAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-puffer".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "PufferLib native Rust C-ABI vectorized RL environments (.puffer.py / .puffer2d.py) for 3D and 2D rigs".into(),
            extensions: vec![".puffer.py".into(), ".puffer2d.py".into(), ".puffer".into()],
            profiles: vec!["pufferlib".into(), "rl-balance".into(), "rl-rig".into(), "rl-rig2d".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![Box::new(PufferEnvExporter)]
    }
}
