# skills

Personal agent skill collection.

## Skills

- **ego-a-website** — open a website with ego-browser and always leave it
  visible in Ego Lite for the user.
- **zerg-max-effort** — coordinate maximum-effort parallel implementation, integration, and verification.

## Plugins

- **wrong-graphics** (`plugins/wrong-graphics/`) — combined Wrong.Systems
  graphics plugin: the `achieve` goal-planner MCP gateway plus vendored
  Clipen, Sculta, Hullyeah, BoneDry, and Jolteon engine sources and skills.
  See `plugins/wrong-graphics/README.md` for build and usage notes.
  (Rootcause is upstream-private and excluded.)

## Layout

```
skills/
  <skill-name>/
    SKILL.md
plugins/
  <plugin-name>/
    plugin.json
    skills/...
    vendor/...
```
