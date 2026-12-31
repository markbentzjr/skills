# skills

Personal agent skill collection.

## Skills

- **brainmaxxing** — bootstrap and operate a Devin-native `brain/` persistent-memory
  vault, with reflect, meditate, ruminate, plan, and review workflows adapted
  from poteto/brainmaxxing.
- **ego-a-website** — open a website with ego-browser and always leave it
  visible in Ego Lite for the user.
- **raptor-protocol** — review the current workspace through five gated
  stages. Reviews stop at the first actionable finding. Implement only
  approved changes, or all safe in-scope actions with `fix all`.
  [Example: clean up a research website without losing evidence](skills/raptor-protocol/references/website-cleanup.md).
- **web-motion** — choose and integrate animation/interaction libraries (GSAP,
  Motion, Lenis, Three.js/R3F, PixiJS, Swiper, Lottie, and friends) so websites
  feel agency-designed rather than AI-generic.
- **zerg-max-effort** — coordinate maximum-effort parallel implementation, integration, and verification.

## Plugins

- **pstack** — the complete Devin-native port of poteto's MIT-licensed
  `pstack` workflow plugin, including `poteto-mode`, workflow skills,
  principle leaves, and the `poteto-agent` subagent. Install it with
  `devin plugins install markbentzjr/skills#skills/pstack` after pushing, or
  `devin plugins install --local ./skills/pstack` while developing locally.

## Layout

```
skills/
  <skill-name>/
    SKILL.md
    references/   optional progressive-disclosure docs
    scripts/      optional helper scripts
    templates/    optional project templates

skills/pstack/     installable Devin plugin subfolder
  .devin-plugin/
  agents/
  skills/
  references/
```
