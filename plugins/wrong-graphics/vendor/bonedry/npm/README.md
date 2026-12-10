# bonedry-3d

**856 KB pure-Rust WebAssembly headless rigging, kinematics & procedural animation engine — CLI, ESM library, and 4-tool stdio MCP server.**

Full documentation, benchmarks, and source: **[github.com/wrong-nebula/bonedry](https://github.com/wrong-nebula/bonedry)**

## CLI

```bash
npx -y bonedry-3d spec
npx -y bonedry-3d eval --strict --out preview_8f.png --out rig.glb --out rig.mjcf --out rig.urdf script.bd

# Unix pipe from Forma / Hullyeah
forma eval -e '...' --scene --out - \
  | hullyeah --in - --out - --preset game \
  | npx -y bonedry-3d eval --in - -e 'load() | rig_from_parts() | animate(duration=2) | turntable()' --out - --format glb > out.glb
```

## 4-Tool MCP Server

```json
{
  "mcpServers": {
    "bonedry": {
      "command": "npx",
      "args": ["-y", "-p", "bonedry-3d", "bonedry-mcp"]
    }
  }
}
```

## JavaScript / TypeScript API

```js
import { evalPipe } from "bonedry-3d";

const { result, artifacts } = await evalPipe(
  `rig = tree_rig("oak", res=28)
   clip = rig | animate(name="breeze", duration=2.0, fps=30, loop=true) | wind_sway(speed=5.5, gust_hz=0.5)`,
  { strict: true, out: ["oak.png", "oak.glb", "oak.usda"] }
);
```
