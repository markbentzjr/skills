# Devin harness reference

Read this file before any playbook. The playbooks in this skill are written for Devin natively; this file owns the operational details they cite: subagent routing, verification surfaces, loop substitutes, and transcript locations. It agrees with the plugin-wide runtime reference (`references/devin-runtime.md` at the plugin root, beside `agents/` and `skills/`), which stays authoritative if the two ever drift.

This skill is a port of the upstream Cursor `pstack` workflow (MIT, see `../UPSTREAM-LICENSE`); that provenance is the only reason Cursor is mentioned here.

## Bundled resources

This port is self-contained under the `poteto-mode` skill directory:

- Principles live as sibling top-level skills at `../principle-<title>/SKILL.md`, where `<title>` is the kebab-case principle name without the `principle-` prefix. Example: read `../principle-prove-it-works/SKILL.md` for **principle-prove-it-works**. The plugin installs these as `/pstack:principle-*`; read the files directly when working inside `poteto-mode` so the lead and implementation workers share one canonical text.
- Routed workflow skills live at `routed/<name>/SKILL.md`. When a playbook says to use **architect**, **swarm**, **arena**, **interrogate**, **benchmark-checklist**, **figure-it-out**, **show-me-your-work**, **unslop**, **technical-writing**, **no-comments**, **tdd**, or **why**, read the matching routed file instead of looking for an installed skill.
- If a playbook names a workflow that is not bundled, say it is unavailable and use the closest direct workflow. Do not invent its result.
- `worker.md` is the worker contract every implementation subagent reads first. `routed/no-comments/comment-sicko.md` is a persona prompt, not an installed agent type: spawn a subagent whose prompt tells it to read that file and follow the persona, and never claim a `comment-sicko` agent type exists.

## Subagents

Use Devin's `run_subagent` and `read_subagent` tools.

- Implementation and writing delegates: `profile: "pstack:poteto-agent"`. This plugin ships that agent locally (`agents/poteto-agent.md` at the plugin root), so prefer it. When it is unavailable in the active session, fall back to `subagent_general` with the same instructions pasted into the prompt; do not fail the workflow.
- Read-only researchers, reviewers, judges, and verifiers: `profile: "subagent_explore"`.
- Parallel lanes: `is_background: true`, then collect results with `read_subagent`.
- Use fresh subagents by default. Resume only when live state is costly to move.

Devin subagents are stateless and cannot ask clarifying questions. Every brief must include the goal, exact scope, file ownership, constraints, verification command or artifact, and expected report shape. Background subagents cannot stop for tool approval, so keep their work inside the repository or approved workspace and avoid commands that need new permissions.

Devin normally disables nested subagents. Do not design a workflow that requires a worker to spawn its own workers unless the active profile explicitly allows nesting. Fan out from the lead agent instead.

If the active harness instructions forbid subagents even after the operator invoked this workflow, execute the same steps serially and label fan-out as not run.

## Models

There is no per-call `model` argument on `run_subagent`. When the operator has run `/pstack:setup-pstack`, prefer the optional custom profiles it created when they are available:

| pstack role | optional profile |
| --- | --- |
| fast implementation / mechanical edits | `pstack-fast` |
| deep design and judgment | `pstack-deep` |
| independent panel seat 1 | `pstack-panel-a` |
| independent panel seat 2 | `pstack-panel-b` |
| independent panel seat 3 | `pstack-panel-c` |

A missing custom profile is not a failure. Fall back to the default routing and say nothing unless the operator asked about model choice. Panels become independent-lens panels when custom profiles are absent: give each seat a distinct evaluation lens and fresh context instead of pretending the seats are different vendors.

## Isolation and external effects

Cloud agents and isolated cloud VMs do not exist in Devin CLI. Use ordinary git worktrees for parallel code-writing lanes:

```sh
git worktree add <path> -b <branch> <base>
```

Keep one lane per worktree. Do not let two workers write the same files or branch. The operator's normal Devin safety rules outrank every playbook: never push, force-push, merge, deploy, delete data, send messages, or take another externally visible action unless the operator explicitly authorized that action in the current session. A playbook saying to merge or publish is not by itself authorization.

Use `gh` for GitHub unless the repository documents another forge CLI. Watch checks with `gh pr checks --watch` and read state with `gh pr view`, in bounded polling passes while the session is active.

## Verification surfaces

Verify against the real artifact. Translate old control-skill wording as follows:

- command-line behavior: run the real CLI, shell command, or test harness and capture output.
- UI behavior: use the project's browser/UI test harness, `browser_preview`, browser automation, screenshots, or desktop computer control when available.
- pre-commit slop strip: apply `../routed/unslop/SKILL.md` directly to the diff and prose. No separate deslop tool exists.
- PR watching: `gh pr checks --watch`, `gh pr view`, bounded polling, and direct review of bot comments.
- hosted review automation and CI bots: treat them as external checks only when the repository independently reports them, and triage their comments per `bot-review-triage.md`.

If the exact surface is unavailable, mark that lane unverified. Never treat a proxy, self-report, or successful compile as proof that user-visible behavior works.

## Loops and unattended work

There is no `/loop` mechanism in Devin. Use one of these instead:

1. a bounded polling loop while the current session is active,
2. a background subagent with a finite watch condition,
3. a checkpoint plus user re-invocation later.

Do not promise unattended operation after the session ends. Long-running work must leave a checkpoint that a cold-start agent can resume.

## Transcripts and session history

Devin CLI session artifacts live under `%APPDATA%\devin\cli\` on Windows and normally under `~/.local/share/devin/cli/` on macOS and Linux. Transcripts are ATIF JSON files in `transcripts/`, with session metadata in `sessions.db`. Filter by `working_directory` through `sessions.db` or session metadata before opening any transcript, and never scan unrelated private transcripts.

If the `brainmaxxing` skill is available, prefer its transcript extraction helper over ad hoc parsing. Otherwise inspect only the minimum current-workspace transcript data needed, preferably in a read-only subagent, and summarize rather than copying raw private content into the main context.

## Questions and external effects

Use `ask_user_question` when available, otherwise ask a concise plaintext question. Use it only for genuine human decisions or irreversible actions.

## Response contract

Keep the upstream output contract: concise, evidence-backed, candid, and explicit about what did not run. When a capability was unavailable, name the substitution or the gap in one line.
