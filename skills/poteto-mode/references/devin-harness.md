# Devin harness adaptation

Read this file before any playbook. The playbook text stays close to upstream Cursor `pstack`; this file is the authoritative translation layer when the two disagree.

## Bundled references

This port is self-contained under the `poteto-mode` skill directory:

- Principles live at `principles/<title>.md`, where `<title>` is the kebab-case principle name without the `principle-` prefix. Example: read `principles/prove-it-works.md` for **principle-prove-it-works**.
- Routed workflow skills live at `routed/<name>/SKILL.md`. When a playbook says to use **architect**, **swarm**, **arena**, **interrogate**, **benchmark-checklist**, **figure-it-out**, **show-me-your-work**, **unslop**, **technical-writing**, **no-comments**, **tdd**, or **why**, read the matching routed file instead of looking for an installed skill.
- If a playbook names a workflow that is not bundled, say it is unavailable and use the closest direct workflow. Do not invent its result.
- `references/poteto-agent-upstream.md` and `routed/no-comments/comment-sicko.md` are reference prompts, not installed agent types.

## Subagents in Devin

Translate Cursor `Task` calls to Devin's `run_subagent` tool:

| Cursor concept | Devin equivalent |
| --- | --- |
| `Task` | `run_subagent` |
| `subagent_type: generalPurpose` or `poteto-agent` | `profile: "subagent_general"` |
| readonly judge, researcher, or verifier | `profile: "subagent_explore"` |
| `run_in_background: true` | `is_background: true` |
| resume an existing agent | `resume` only when the workflow explicitly justifies it |

Devin has no per-subagent `model` argument and none of the Cursor model slugs exist here. Ignore every Cursor model slug, model family fallback, reasoning-level selector, `pstack-models.mdc` line, and `/setup-pstack` instruction. Use the session's default model. When upstream asks you to choose a reasoning level, instead match scope and context size to the job.

Devin also has no custom `poteto-agent` type. Recreate it in the prompt:

1. Start implementation-worker prompts with `Read <skill-dir>/worker.md before anything else.`
2. Tell the worker to read `<skill-dir>/SKILL.md` and the exact routed or principle files it needs.
3. Include the user goal, exact scope, file paths, verification bar, and output artifact paths. Devin subagents are stateless and cannot ask clarifying questions.
4. Use a fresh subagent by default. Pass the prior report and relevant paths rather than resuming unless live state is genuinely costly to move.

For `no-comments`, spawn a `subagent_general` or `subagent_explore` whose prompt tells it to read `routed/no-comments/comment-sicko.md` and follow that persona. Do not claim a `comment-sicko` agent type exists.

Background subagents cannot stop to ask for tool approval. Keep their work inside the repository or approved workspace, avoid commands that need new permissions, and collect their results with `read_subagent`.

If the active harness instructions forbid subagents even after the operator invoked this workflow, execute the same steps serially and label fan-out as not run.

## Isolation and external effects

Cursor cloud agents and isolated cloud VMs do not exist in Devin CLI. Use ordinary git worktrees for parallel code-writing lanes:

```sh
git worktree add <path> -b <branch> <base>
```

Keep one lane per worktree. Do not let two workers write the same files or branch. The operator's normal Devin safety rules outrank every playbook: never push, force-push, merge, deploy, delete data, send messages, or take another externally visible action unless the user explicitly authorized that action in the current session. A playbook saying to merge or publish is not by itself authorization.

Use `gh` for GitHub unless the repository documents another forge CLI. Do not require Graphite or Origin. Cursor's `scripts/watch-pr` watcher is not bundled, so use `gh pr checks --watch`, bounded polling, or a background subagent.

## Control surfaces and verification

`cursor-team-kit` is not installed here. Translate its named tools rather than pretending they ran:

- `/deslop` before commit: read `routed/unslop/SKILL.md` and apply it directly to the diff and prose.
- `control-ui`: use the project's own UI test harness, `browser_preview`, browser automation, screenshots, or the computer-control tool when appropriate.
- `control-cli`: run the real CLI or shell command and capture its output.
- Other control skills: use the closest real artifact interface available in the repository.

Verification must still be against the real artifact. If the exact surface is unavailable, say so and mark the result inconclusive instead of treating a proxy as a pass.

## Loops, transcripts, and Cursor-only services

- Cursor `/loop` does not exist in Devin. Use a bounded polling loop while the session is active, a background subagent that finishes, or ask the user to re-invoke the workflow later. Do not promise unattended operation after the session ends.
- Cursor Plan Mode and custom modes do not exist here. The user's current Devin mode still wins. In Plan mode, produce the plan only.
- Cursor Bugbot, Cursor automations, Cursor cloud agents, Cursor sidebar state, Cursor model picker, and `/setup-pstack` have no equivalent. Skip those parts explicitly or translate them to local review.
- Cursor transcript paths do not apply. Devin CLI transcripts live under the Devin config directory, for example `%APPDATA%\devin\cli\transcripts` on Windows. Use workspace filtering and never read unrelated private transcripts. If the `brainmaxxing` skill is available, its transcript extraction script is the preferred parser.
- `AskQuestion` maps to Devin's `ask_user_question`. Use it only for genuine human decisions or irreversible actions.
- `TodoWrite` maps to `todo_write`.

## Response contract

Keep the upstream output contract: concise, evidence-backed, candid, and explicit about what did not run. When a Cursor-only capability was skipped, name the substitution or the gap in one line.
