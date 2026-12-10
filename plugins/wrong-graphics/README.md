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

## Installing on Devin CLI

Devin CLI does not expand `${CLAUDE_PLUGIN_ROOT}` inside hook commands, so
`hooks/hooks.json` resolves `jit_router.py` by falling back to the newest copy
found under `%APPDATA%\devin\cli\plugins_cache\cache\*wrong-graphics*\` — no
post-install step is required, and the hook fails open (exit 0, no output) if
the script cannot be found.

If a prompt is ever blocked with `can't open file 'C:\hooks\jit_router.py'`,
the installed copy predates this fallback: rewrite both `command` and
`powershell` in the installed `hooks/hooks.json` to use the absolute path to
that copy's `hooks\jit_router.py`, or re-copy this repo's `hooks/hooks.json`
over it.

Verify after install:

    echo {"prompt":"test"} | python <installed-plugin>/hooks/jit_router.py

Expected: `{}` or JSON output — never a "can't open file" error.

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
