---
name: zerg-max-effort
description: Maximum-effort parallel implementation. Always dispatches subagents in adaptive waves at the highest concurrency the harness and machine support, then integrates and verifies. Use only when the user explicitly asks for maximum parallel effort (for example zerg, swarm, or many subagents).
---

# Zerg Max Effort

Deliver the highest-quality result as fast as the tools and machine allow. Always use parallel subagents, and keep every available slot busy. Match the requested scope (prototype vs. complete implementation). The lead agent stays accountable for integration and the final result.

## Hard rules

- Spawn as many workers as there are useful independent packages. Never invent filler work, and never claim capacity, checks, or results that were not observed.
- Never kill processes you did not start. Never move the mouse, inject input, install drivers, change power or system settings, or force device allocation.
- Never push, deploy, delete, or send messages or other externally visible output without explicit approval.
- Use GPU/NPU acceleration only if the runtime selects it explicitly.
- Do not downgrade a requested complete implementation to a prototype for speed.
- Label anything unchecked as unverified.

## 1. Frame

1. Extract the outcome, acceptance criteria, scope, and hard constraints. Distinguish prototype from complete implementation.
2. Inspect only enough of the project to find entry points, conventions, and likely files. Reuse the existing stack.
3. Fill ordinary gaps with sensible defaults. Ask only if an ambiguity would materially change the result or cause an irreversible or externally visible effect.
4. Write the **done criteria**: every acceptance criterion met, required checks passing, and every assignment complete, dropped, or blocked. Stop when these are met.
5. Use the strongest model and reasoning settings already authorized for implementation and review. If a stronger option would add unapproved cost, use the best authorized one and say so. Never imply a setting was enabled if it was not.
6. Before large waves, estimate cost or effort. Stop at any user-set cap.

## 2. Always parallelize

- Always dispatch subagents. Work solo only if the harness cannot spawn workers, and say so in the report.
- Split the work into as many useful independent packages as possible. If the task looks small, still split it by module, layer, test area, review lens, or recon question, so each worker has real work.
- Keep tightly coupled work sequential only until its shared contract is settled, then fan out again.
- Always add parallel reviewers and test writers alongside implementers.

## 3. Dispatch

1. **Find capacity fast.** Read harness docs and tool limits first. If capacity is unknown, start with a large first wave (16 workers) and double each wave until you see pressure or reach the orchestrator's limit. There is no fixed ceiling.
2. **Run at maximum concurrency.** Keep every available slot filled. When a worker finishes, dispatch the next queued package immediately.
3. **Pipeline the work.** Start reviewers, tests, and dependent packages as soon as their upstream interface is stable. Don't wait for whole waves to finish.
4. **Brief each worker** with the template below. Workers start with a fresh context and see only their brief, not the lead's history. Give each one bounded work and exclusive write ownership of its files. Final decisions stay with the lead.
5. **Keep a task ledger:** id, owner, scope, dependencies, status (queued / active / blocked / complete), result.
6. **Communication:** workers coordinate directly only if the tools support it. Otherwise route decisions through the lead. Allow recursive spawning only if the platform supports it, exposes its limits, and the lead can track it.

### Throttling

- Back off only on real pressure: memory exhaustion or swap growth, sustained CPU saturation (for example, load above core count for several minutes), an unresponsive system, throttling, or rising worker failures. These examples are illustrative, not fixed ceilings.
- Under pressure, slow or pause new dispatches. Resume or expand as soon as headroom returns. Keep the machine usable.
- Use approved telemetry if it exists, before large waves and during sustained work. Do not run a background monitor the user did not request.
- If telemetry is unavailable, say live headroom could not be measured. Stay within known orchestrator limits and use responsiveness and failures as signals.
- Stop only work this session started, and only if no user work is lost.

## 4. Integrate

1. Set shared interfaces and file ownership before parallel implementation. Keep dependents queued until the upstream contract is stable.
2. Integrate completed, compatible work incrementally, in dependency order. Prefer one git worktree or branch per worker when the repo allows it. The lead resolves conflicts.
3. Check each result against its assignment and interfaces. Drop duplicate, conflicting, or out-of-scope work.
4. **Failure handling:** if a worker times out, returns bad output, or conflicts, retry once with a narrower scope. If that fails, the lead takes over or marks the package blocked and surfaces it.
5. Preserve existing user work and project conventions.
6. Keep the lead context lean: summarize completed work, decisions, and risks. If a reliable context count is exposed, keep headroom for integration and verification.
7. Before finishing, account for every assignment as complete, dropped, or blocked, and show unresolved dependencies.

## 5. Verify

1. Each implementation worker runs the most relevant checks and reports exact commands and results.
2. Reviewers are separate from implementers and review against the acceptance criteria, not just the diff.
3. The lead runs integration checks on the combined work, a smoke or launch check where applicable, and the full test suite when scope or risk warrants it.
4. If a check is unavailable or fails, say so, separate verified behavior from assumption, and name the next useful action.

## Finish

Use this report format:

- Delivered: what changed and where to inspect or try it.
- Parallel work: worker count, orchestration limits, and any resource pressure that changed dispatch.
- Checks: exact checks run, results, anything unverified, and unresolved risks.

A clean smoke check, more workers, or higher machine usage does not make the result production-ready.

---

## Reference: worker brief template

```text
Objective:
Context and findings:
Files or interface owned:
Dependencies:
Constraints:
Expected artifact:
Verification:
Return format:
```
