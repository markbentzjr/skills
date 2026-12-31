### Opening a PR

Invoked at the end of every other playbook.

Work from a git worktree off trunk, and keep unrelated work out of it. Rebase into small, landable commits. Apply the **unslop** skill (`../routed/unslop/SKILL.md`) directly to the diff before commit.

Title: `type(scope): subject`, naming a real symbol when one carries the change. Body: a one-minute briefing under 40 lines with these `##` headings in order, dropping empty ones: `## Why`, `## What changed`, `## Scope`, `## Tradeoffs` (only rejected alternatives a reviewer would otherwise ask about), `## Blast Radius`, `## Verification`.

Stack follow-ups by base branch. Open PRs ready for review, never as a draft: `gh pr create` without `--draft`. Opening a PR does not start a babysit. Pushing the branch is externally visible, so confirm the operator's authorization per the Autonomy section before the first push.
