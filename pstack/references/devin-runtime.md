# Devin runtime translation for pstack

This file is authoritative when older pstack wording assumes Cursor. Follow it whenever a skill, playbook, or reference in this plugin mentions Cursor-only tools, model slugs, transcript paths, cloud agents, or `/loop`.

## Subagents

Use Devin's `run_subagent` and `read_subagent` tools.

| Older pstack wording | Devin equivalent |
| --- | --- |
| `Task` | `run_subagent` |
| `subagent_type: generalPurpose` | `profile: "subagent_general"` |
| `subagent_type: poteto-agent` | `profile: "pstack:poteto-agent"` when the plugin agent is available locally; otherwise `subagent_general` with the same instructions pasted into the prompt |
| read-only researcher, reviewer, judge, or verifier | `profile: "subagent_explore"` |
| `run_in_background: true` | `is_background: true` |
| resume an existing agent | `resume` only when live state is costly to move |

Devin subagents are stateless and cannot ask clarifying questions. Every brief must include the goal, exact scope, file ownership, constraints, verification command or artifact, and expected report shape. Use fresh subagents by default. Collect background results with `read_subagent`.

`pstack:poteto-agent` is a plugin custom subagent and currently loads only in local Devin CLI/Desktop sessions, not cloud sessions. If it is unavailable, use `subagent_general`; do not fail the workflow.

Devin normally disables nested subagents. Do not design a workflow that requires a worker to spawn its own workers unless the active profile explicitly allows nesting. Fan out from the lead agent instead.

## Models

There is no per-call `model` argument on `run_subagent`. Cursor slugs such as `composer-2.5-fast`, `gpt-5.5-high-fast`, `claude-opus-4-8-thinking-xhigh`, `claude-fable-*`, and `gemini-*-neon-*` are invalid here. Ignore them.

Default routing:

- implementation and writing: `pstack:poteto-agent` or `subagent_general`
- research, review, verification, and judging: `subagent_explore`

If the user has run `/pstack:setup-pstack`, prefer the custom profiles it created when they are available:

| pstack role | optional profile |
| --- | --- |
| fast implementation / mechanical edits | `pstack-fast` |
| deep design and judgment | `pstack-deep` |
| independent panel seat 1 | `pstack-panel-a` |
| independent panel seat 2 | `pstack-panel-b` |
| independent panel seat 3 | `pstack-panel-c` |

A missing custom profile is not a failure. Fall back to the default routing and say nothing unless the user asked about model choice. Multi-model panels become independent-lens panels when custom profiles are absent: give each reviewer a distinct evaluation lens and fresh context instead of pretending they are different vendors.

## Verification surfaces

Verify against the real artifact. Translate old control-skill wording as follows:

- `control-cli`: run the real CLI, shell command, or test harness and capture output.
- `control-ui`: use the project's browser/UI test harness, `browser_preview`, browser automation, screenshots, or desktop computer control when available.
- `/deslop`: apply the `unslop` skill directly to the diff and prose; do not claim a separate deslop tool ran.
- `babysit`: use `gh pr checks --watch`, `gh pr view`, bounded polling, and direct review of bot comments.
- Cursor Bugbot and Cursor automations: unavailable; treat them as external checks only if the repository independently reports them.

If the exact surface is unavailable, mark that lane unverified. Never treat a proxy, self-report, or successful compile as proof that user-visible behavior works.

## Loops and unattended work

Cursor `/loop` does not exist in Devin. Use one of these instead:

1. a bounded polling loop while the current session is active,
2. a background subagent with a finite watch condition,
3. a checkpoint plus user re-invocation later.

Do not promise unattended operation after the session ends. Long-running work must leave a checkpoint that a cold-start agent can resume.

## Transcripts and session history

Cursor transcript locations do not apply. On Windows, Devin CLI session artifacts normally live under `%APPDATA%\devin\cli\`; transcripts are ATIF JSON files in `%APPDATA%\devin\cli\transcripts`, with session metadata in `sessions.db`. On macOS and Linux, session artifacts normally live under `~/.local/share/devin/cli/`. Use `sessions.db` or session metadata to filter by `working_directory`. Never scan unrelated private transcripts.

If the `brainmaxxing` skill is available, prefer its transcript extraction helper over ad hoc parsing. Otherwise inspect only the minimum current-workspace transcript data needed, preferably in a read-only subagent, and summarize rather than copying raw private content into the main context.

## Questions and external effects

`AskQuestion` maps to Devin's `ask_user_question` when available; otherwise ask a concise plaintext question. Use it only for genuine human decisions or irreversible actions.

The operator's Devin safety rules outrank every pstack playbook. Never push, force-push, merge, deploy, delete data, send messages, update tickets, or take another externally visible action unless the user explicitly authorized that action in the current session. A playbook mentioning publication is not authorization.
