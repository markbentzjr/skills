---
name: show-me-your-work
description: "Keep a reviewable decision trail for long-running or multi-phase work: a TSV log with one row per decision (what, why, evidence, result). Local by default; commit it when a reviewer needs the trail to trust the result. Use for /pstack:show-me-your-work, autonomous or multi-phase runs, or work a human reviews after stepping away."
triggers: [user]
---

# Show me your work

For work a human reviews after the fact, a decision trail lets them reconstruct what was decided, why, and on what evidence, without rerunning the work or reading the whole transcript. Keep one canonical log so the trail is consistent and a future agent can find it.

## The format

A single TSV file, one row per decision. TSV because GitHub renders it as a sortable table, `column -s$'\t' -t` and spreadsheets read it, and a row appends with one command. Cells stay single-line. Evidence is a pointer, not prose.

Copy `references/decision-log-template.tsv` (the header row) to start a clean log. Columns:

- **ts.** ISO8601 timestamp. The timeline axis.
- **phase.** The phase or workstream.
- **decision.** What was chosen or done, one line.
- **why.** The reason in plain words. If a principle drove it, say it plainly (`explored options first, this was a one-way door`), not as a jargon tag.
- **evidence.** A link or path that proves it: commit SHA, PR number, `file:line`, or an artifact, trace, or screenshot path. Never a paragraph.
- **result.** The outcome or predicate state: `tests green`, `reverted`, `pixel-diff 0`, `INCONCLUSIVE`, `open`.

An example, plain-spoken so a reviewer reads it at a glance. This is illustration only; don't copy these rows into a real log.

```
ts	phase	decision	why	evidence	result
2026-05-24T09:02:00Z	frame	counted the work first, about 100 components and roughly 75 hours	wanted to know the size before starting a long run	commit 3a9f1c2	found 5 things to sort out before starting
2026-05-24T09:40:00Z	harness	took screenshots of the old version before changing anything	so we can compare old against new and catch any visual change	scripts/snapshot.sh, baseline/	saved 120 reference screenshots
2026-05-24T11:15:00Z	widget	moved the widget styles over without changing how it looks	keep the change small and the result identical	commit 7c21e0a, pixel-diff 0	looks identical, tests pass
2026-05-24T12:30:00Z	widget	threw out a helper's work because its screenshots were blank	checked the real files instead of trusting its summary	worktree reset	reverted, tightened the instructions for next time
```

## Logging a row

Write each entry the way you'd tell a teammate what you did. Plain words, concrete actions, no AI speak or abstract jargon (the **unslop** skill applies to log text too). A reviewer should understand each row without decoding it.

Use the helper so rows stay well-formed: `scripts/log.sh <logfile> <phase> <decision> <why> <evidence> <result>`. It stamps `ts`, writes the header on first use, strips stray tabs/newlines, and prefixes any cell starting with `=`, `+`, `-`, or `@` with a single quote so a reviewer opening the log in a spreadsheet doesn't trigger formula execution. A bare `printf` appending a row works too, but mind those same bytes if cells come from generated or user-supplied text.

Log decision points and checkpoints, not every action: a fork chosen, a unit completed with its verification result, a pivot or revert with its trigger, a blocker surfaced, a gate fixed. For loop runs, one row per iteration. Skip the trivial and self-evident.

## Where it lives

By default the log is a working artifact, not committed. Keep it at `decisions.tsv` in the work dir, or `.audit/<work-slug>.tsv` when several efforts run at once, and leave it out of git. Most work doesn't need a committed trail; the local log still keeps the run honest and can be discarded after.

Commit it only when the work is ambitious enough that a reviewer needs the trail to trust the result: a large cross-language port, a multi-week migration, anything where confidence has to be shown rather than assumed. A committed log renders as a table in the PR.

## Rules

- One row is one decision or checkpoint. If it doesn't fit on one line, the decision isn't crisp yet.
- Append-only. A wrong call gets a new row that supersedes it. Never edit or delete history.
- Prefer evidence produced by committed scripts over hand-made one-offs, so a reviewer can re-run it (the **encode-lessons-in-structure** principle skill).

## Audit the log against the transcript

At the end of the run, before handing back, check the log told the truth. Resolve this run's current-workspace Devin transcript without assuming the system prompt names a transcript directory:

- On Windows, Devin CLI session artifacts normally live under `%APPDATA%\devin\cli\`. On macOS/Linux they normally live under `~/.local/share/devin/cli/`; use the platform-equivalent Devin CLI data directory when it differs.
- Prefer `devin list --format json` from the workspace root. If that is insufficient, open `sessions.db` read-only and filter session rows by normalized `working_directory` to those inside the canonical workspace root or an explicitly added workspace directory, excluding hidden/internal rows.
- Read only the matching `transcripts/<session-id>.json` ATIF file. Never enumerate or scan unrelated transcripts; they are private conversations from other workspaces.
- If the **brainmaxxing** skill is available, prefer its transcript extraction helper. Otherwise inspect the minimum current-workspace transcript data needed and summarize rather than copying raw private content into the main context.
- If no in-scope transcript resolves, use a concise digest of the run and mark transcript audit as partially verified.

Walk the log against what actually happened:

- Every row maps to a real action. Cut invented or aspirational entries.
- Each row's evidence resolves and shows what the row claims.
- A fork, pivot, or abandoned approach that shaped the work but isn't logged is a gap. Add it.
- Drop padding. If nobody would audit a row, it doesn't earn its place.

Fix the log, not the story. If the work diverged from what a row claims, the row is wrong.

## Independent review of the trail

Before handing back, spawn a fresh `run_subagent` reviewer. Self-review is not a substitute; the point is fresh eyes you cannot bring yourself. Prefer a custom `pstack-deep`, `pstack-panel-a`, `pstack-panel-b`, or `pstack-panel-c` profile when one is available and its pinned model is known to differ from the model that did the work. If no suitable custom profile exists, use `subagent_explore` as an independent-lens reviewer. Do not claim cross-model review unless the model difference is actually known; Devin does not expose a per-call model argument and may not label the built-in subagent model.

The reviewer prompt must include the decision-log path, the transcript path or digest, the exact scope, and a no-writes constraint. If the transcript is unavailable, pass the digest and tell the reviewer to treat transcript-dependent claims as partially verified. The reviewer scans for what the user should pay attention to. Not a redo of the work, a scan for what's suboptimal or risky:

- Decisions logged with weak or absent evidence.
- Verification steps skipped or claimed without proof in the transcript or digest.
- Choices that look risky in hindsight (premature, scope-creeping, papering over a symptom).
- Gaps the user would otherwise miss on a casual skim.

If subagents are unavailable or disabled, say independent review did not run rather than pretending a self-review satisfies it.

Every reply for a run that produced a trail ends with an "Attention" section. Lead with the reviewer identity on its own line: `reviewed by <profile>`; add the pinned model in parentheses only when it is known, otherwise add `(independent lens)`. Then list each flag pointing to specific rows or moments. "No flags" is a valid value; the reviewer identity is not. The self-audit asks if the log told the truth; this asks what the user should still scrutinize even when it did.

## Reviewing the trail

Read top to bottom, follow the evidence pointers, spot-check. GitHub renders a committed TSV as a table; `column -s$'\t' -t decisions.tsv` renders it in a terminal. A row whose evidence doesn't resolve, or whose result is unverified, is the audit catching a gap.

## Composing this skill

Other skills route their audit trail here instead of inventing one. Reference it by name and let it own the format; don't restate the columns.
