# wrong-graphics — Combined Wrong.Systems Graphics Plugin

One self-contained plugin bundling the `achieve` Goal Planner MCP gateway and
the vendored Wrong.Systems headless 2D/3D engine stack.

## Contents

```
plugin.json          plugin manifest (combined, covers all engines)
mcp_config.json      MCP server entry: python vendor/planner/gateway.py
hooks.json, hooks/   JIT prompt router (jit_router.py + rules.yaml)
skills/              SKILL.md per component (planner + 5 engines)
vendor/              full upstream sources, sibling layout the gateway
                     auto-discovers (STACK_REPOS root):
  planner/           achieve gateway (Python 3.10+, zero-dep)
  clipen/            2D / SVG / .ai vector CAD engine (Rust)
  sculta/            B-rep 3D modeling engine (Rust, GPL-3.0)
  hullyeah/          mesh conditioning / UV / collision hulls (Rust)
  bonedry/           rigging / kinematics / animation (Rust)
  jolteon/           path-traced renderer (Rust)
output/              gateway render/cache output dir (created at runtime)
```

## Engine binaries

The gateway looks for `vendor/<engine>/target/release/<bin>` (or on `PATH`,
or a `vendor/<engine>/bin/<engine>-mcp.mjs` Node/WASM fallback), where `<bin>`
is: `clipen` (+ `mcp` arg), `sculta-mcp`, `hullyeah-mcp`, `bonedry` (+ `mcp`
arg), `jolteon-mcp`.

### Build natively (recommended)

```bash
# Windows (windows-gnu toolchain works without MSVC)
cd vendor/<engine> && cargo build --release
```

Upstream releases only ship Linux/macOS binaries. On Windows either build
from the vendored source (stable `x86_64-pc-windows-gnu` toolchain) or run
the release binaries under WSL.

### WASM fallback

Clipen, Sculta, Hullyeah, and BoneDry ship `.wasm` builds + `*-mcp.mjs`
wrappers — usable via `node` with no compilation. Jolteon is native-only.

## Not included

- **rootcause** (terrain/erosion engine) — not yet public under
  `wrong-nebula`. DAG nodes using `"engine": "rootcause"` will fail until it
  is released or obtained separately; everything else works.

## Licensing note

Vendored upstream code keeps its own licenses: `sculta` is GPL-3.0, the
planner and most engines are MIT/Apache-2.0 — see each `vendor/<engine>/`
LICENSE before redistributing.
