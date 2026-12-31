# pstack

Devin-native port of [poteto](https://x.com/poteto)'s rigorous engineering workflow skills. Upstream pstack is MIT-licensed by Lauren Tan; see `LICENSE`. This port starts from upstream snapshot `poteto/plugins@74dd2291e8e37b12fd6dc49b2acbd655c6bdaf12`.

pstack is built around a simple operating posture: go deep first, write less slop, verify against the real artifact, and parallelize only when each lane is independently reviewable.

## Install

From GitHub, after this repository is pushed:

```bash
devin plugins install markbentzjr/skills#skills/pstack
```

For local development from a checkout of this repository:

```bash
devin plugins install --local ./skills/pstack
```

Then invoke skills with the plugin namespace, for example `/pstack:poteto-mode`.

## Make it yours

`poteto-mode` is poteto's style. You may not want exactly that.

- Use `/pstack:automate-me` to draft a personal `<your-name>-mode` skill from how you actually work.
- Use `/pstack:setup-pstack` to detect your available Devin models and optionally write role-based custom subagent profiles. Devin does not pass a model on each subagent call, so pstack uses stable profiles rather than Cursor-style per-call model slugs.

## Usage

Use `/pstack:poteto-mode` at the start of a non-trivial task. It reads your request, picks a playbook, routes to the other skills as the steps fire, and keeps verification tied to the real artifact.

The playbook set includes investigation, bug fix, performance, runtime and trace forensics, feature work, refactoring, prototypes, visual parity, skill authoring, evals, PR babysitting/shipping, autonomous runs, session pickup, pause safely, multi-phase plans, and worktree cleanup.

## Skills

| skill | use it when |
|---|---|
| `/pstack:poteto-mode` | default entry point for any non-trivial task |
| `/pstack:how` | you want a walkthrough of how a subsystem works |
| `/pstack:why` | you want the design rationale and evidence trail behind a decision |
| `/pstack:architect` | caller usage, types, and module shape should be settled before code |
| `/pstack:arena` | you want several independent attempts, then the best parts grafted together |
| `/pstack:interrogate` | you want independent reviewers to challenge a diff or design |
| `/pstack:automate-me` | you want your own `-mode` skill drafted from your working style |
| `/pstack:setup-pstack` | you want role-based Devin subagent profiles for pstack |
| `/pstack:reflect` | a long task landed and you want the lesson captured as a skill edit |
| `/pstack:tdd` | there is a cheap local regression-test path and you want the failing test first |
| `/pstack:typescript-best-practices` | you are reading or editing TypeScript |
| `/pstack:figure-it-out` | no narrower playbook fits |
| `/pstack:show-me-your-work` | you want a reviewable decision trail |
| `/pstack:unslop` | you are cleaning AI tells out of writing |

The `principle-*` skills are short leaf references used by `poteto-mode` and the workflow skills.

## Subagents

pstack ships `pstack:poteto-agent`, a local Devin custom subagent profile that reads `poteto-mode` before doing delegated work. Plugin custom subagents are available in local Devin CLI/Desktop sessions; in cloud sessions or if the profile is unavailable, use `subagent_general` with the same instructions pasted into the prompt.

Devin's built-in routing is:

- implementation and writing: `pstack:poteto-agent` or `subagent_general`
- research, review, verification, and judging: `subagent_explore`

Read `references/devin-runtime.md` for the authoritative Cursor-to-Devin translation layer used throughout this plugin.

## License

MIT. Upstream copyright remains with Lauren Tan; see `LICENSE`.
