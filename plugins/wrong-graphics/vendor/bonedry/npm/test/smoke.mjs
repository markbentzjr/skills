import assert from "node:assert/strict";
import { createBoneDryWasm, evalPipe } from "../lib/runtime.mjs";

const { result, artifacts } = await evalPipe(
  `
  rig = tree_rig("oak", res=24)
  clip = rig | animate(name="breeze", duration=2.0, fps=30, loop=true)
    | wind_sway(speed=5.5, gust_hz=0.5, dir=(1, 0.25, 0))
    | lint(swept_collision=false)
  `,
  {
    strict: true,
    out: ["oak.png", "oak.glb", "oak.mjcf", "oak.urdf", "oak.usda"],
  }
);

assert.equal(result.links, 9);
assert.equal(result.lint, undefined, "expected 0-token clean lint");
assert.ok(artifacts.some((a) => a.path === "oak.png" && a.bytes.length > 1000));
assert.ok(artifacts.some((a) => a.path === "oak.glb" && Buffer.from(a.bytes.slice(0, 4)).toString("ascii") === "glTF"));
assert.ok(artifacts.some((a) => a.path === "oak.mjcf"));
assert.ok(artifacts.some((a) => a.path === "oak.urdf"));
assert.ok(artifacts.some((a) => a.path === "oak.export_loss_report.json"));
assert.ok(artifacts.some((a) => a.path === "oak.usda"));

// Verify virtual-FS `.glb` round-trip mounting
const glbArt = artifacts.find((a) => a.path === "oak.glb");
const rt = await createBoneDryWasm();
rt.mountFile("-", glbArt.bytes);
const spec = rt.callJson({ cmd: "spec" });
assert.equal(spec.resp.ok, true);
assert.ok(spec.resp.text.includes("BoneDry-Pipe"));
assert.ok(spec.resp.text.includes("--2d"));
const spec2d = rt.callJson({ cmd: "spec", topic: "--2d" });
assert.equal(spec2d.resp.ok, true);
assert.ok(spec2d.resp.text.includes("load_svg"));
const gbnf = rt.callJson({ cmd: "spec_gbnf" });
assert.equal(gbnf.resp.ok, true);
assert.ok(gbnf.resp.text.includes("op_name"));

// Verify 2D rigging, walk cycle, SVG, Spine 4.2, and Godot 4 2D parity in WASM
const res2d = await evalPipe(
  `
  rig = biped_2d("hero_wasm", style="side")
  clip = rig | animate(name="walk_2d", duration=1.0, fps=30, loop=true)
    | walk_cycle(stride=0.72, speed=1.4, step_height=0.11, bounce=0.032)
    | lint(swept_collision=false, foot_slide=true)
  `,
  {
    strict: true,
    out: ["hero2d.png", "hero2d.spritesheet.png", "hero2d.svg", "hero2d.spine.json", "hero2d.godot2d.tscn"],
  }
);
assert.equal(res2d.result.links, 13);
assert.ok(res2d.artifacts.some((a) => a.path === "hero2d.png" && a.bytes.length > 1000));
assert.ok(res2d.artifacts.some((a) => a.path === "hero2d.atlas.json"));
const spine2d = res2d.artifacts.find((a) => a.path === "hero2d.spine.json");
assert.ok(spine2d && new TextDecoder().decode(spine2d.bytes).includes('"deform"'));
assert.ok(res2d.artifacts.some((a) => a.path === "hero2d.godot2d.tscn"));

console.log(`bonedry-3d npm smoke test PASS (3D: ${artifacts.length} + 2D: ${res2d.artifacts.length} artifacts verified)`);
