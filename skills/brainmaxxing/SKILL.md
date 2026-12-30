---
name: brainmaxxing
description: >-
  Use for Devin-native persistent project memory in a brain/ vault: bootstrap the vault,
  add durable knowledge, reflect after corrections, audit or prune memory, mine Devin
  transcripts, or write brain-backed plans and reviews. Triggers: brainmaxxing, brain/,
  "remember this", reflect, meditate, ruminate, or an explicit brain-backed plan/review.
argument-hint: "[bootstrap|brain|reflect|meditate|ruminate|plan|review] [target]"
---

# Brainmaxxing

Devin-native persistent memory, adapted from [poteto/brainmaxxing](https://github.com/poteto/brainmaxxing) (MIT, see `UPSTREAM-LICENSE`). The memory store is a project-local Obsidian vault at `brain/`.

Devin does not need Claude's session hooks. Bootstrapping adds a small `AGENTS.md` rule instead, so future Devin sessions know to read relevant brain files. Use the mode references below rather than loading every workflow.

In commands, replace `<skill-dir>` with the directory containing this `SKILL.md`.

## Choose the mode

Use the first argument when present. Otherwise infer from the request:

| Mode | Use when | Read next |
| --- | --- | --- |
| `bootstrap` | Install or repair `brain/` in the current project | [references/bootstrap.md](references/bootstrap.md) |
| `brain` | Directly add, edit, organize, or inspect memory | [references/brain.md](references/brain.md) |
| `reflect` | Wrap up a session, preserve a correction, or respond to "remember this" | [references/reflect.md](references/reflect.md) |
| `meditate` | Audit, prune, merge, or improve the vault and related agent instructions | [references/meditate.md](references/meditate.md) |
| `ruminate` | Mine past Devin sessions for repeated corrections and uncaptured knowledge | [references/ruminate.md](references/ruminate.md) |
| `plan` | Write a phased implementation plan into `brain/plans/` | [references/plan.md](references/plan.md) |
| `review` | Perform a principle-grounded review without editing code | [references/review.md](references/review.md) |

If the user names no mode but the request is clearly about persistent memory, use `reflect` for session learnings and `brain` for direct vault edits. If the project has no `brain/` yet, bootstrap it for memory-capture requests. For plan, review, audit, or history-mining requests, tell the user no brain exists and ask whether to bootstrap one first.

## Rules for every mode

- Treat `brain/` as project memory, not a scratchpad. Store durable knowledge that would help a different task or future session.
- Do not store secrets, credentials, private keys, access tokens, or sensitive personal data. Refer to where such configuration lives without recording the secret value.
- Prefer updating an existing note over creating overlapping notes.
- Keep one topic per file, lowercase hyphenated filenames, and `[[wikilink]]` indexes.
- After adding or removing brain files, update the relevant index manually or run:

  ```bash
  python <skill-dir>/scripts/index_brain.py brain
  ```

- Use `todo_write` for multi-step meditate, ruminate, plan, and review work.
- Delegate bulky exploration or transcript analysis to Devin subagents with fresh context. Use `subagent_explore` for read-only investigation and `subagent_general` only when the delegate must write files.
- When a learning can be enforced by a script, lint rule, test, schema, or runtime check, encode it structurally instead of writing only prose.
- `plan` and `review` do not implement code. Their deliverable is the plan or review itself.

## Outputs

End with a compact summary naming files created, updated, merged, or deleted. For audits and history mining, separate findings from applied changes. For planning and review, stop after presenting the deliverable unless the user explicitly asks for implementation.
