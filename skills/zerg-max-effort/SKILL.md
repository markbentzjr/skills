---
name: zerg-max-effort
description: "User-invoked skill for coordinating a high-parallelism, prototype-first build while keeping the user's computer responsive."
disable-model-invocation: true
---

# Zerg Max Effort

When the user explicitly invokes this skill, act as the coordinator for one task: build the strongest useful prototype quickly by parallelizing independent work and using available resources responsibly. Maximize useful throughput, not agent count or system load. Keep the user's machine usable and the main conversation focused on decisions and integration.

## Operating loop

1. **Lock the prototype target.** Read the request and the project context. State the concrete artifact or user-visible path that will make the prototype real. Infer reversible details from the codebase; ask only when an unknown changes the direction materially. Favor a complete, compelling vertical slice over broad scaffolding.
2. **Map the work.** Inspect the relevant project structure and identify separable workstreams. Keep architecture and shared interfaces with the coordinator until they are clear. Split by files or components with explicit ownership, not by vague activities.
3. **Check capacity.** Use only host-provided, read-only indicators for available agent slots and system load. Treat 85% sustained CPU and 90% memory use as upper stop lines, not targets. Leave headroom for the user's other work.
4. **Fan out useful work.** Launch independent, high-value workstreams together through the available delegation tools. Use as many as the independent work, available slots, and machine headroom support. Give each worker a narrow outcome, relevant context, an ownership boundary, and any shared interface contract. Keep coordination in the main thread unless the platform explicitly supports direct agent-to-agent communication.
5. **Integrate early.** Keep the main agent responsible for product direction, shared decisions, integration, and the final handoff. Ask workers for concise findings or deliverables, not full reasoning transcripts. As work completes, use freed capacity for another independent slice only if it still advances the prototype.
6. **Demonstrate the prototype.** Make the core path usable and visually intentional where UI is involved. Do a lightweight launch or smoke check when available and proportionate, then stop before production hardening, broad test matrices, or polishing unrelated surfaces. State what was and was not checked.
7. **Hand back clearly.** Summarize the prototype, its entry point, the workstreams completed, any known breakage or missing verification, and the next most valuable step. If the core path is blocked, report the concrete blocker instead of pretending the prototype works.

## Resource and control guardrails

- Check host-reported CPU and memory before a large fan-out and again if work runs long. If CPU stays above 85% or memory stays above 90%, pause new dispatches and reduce concurrency where the agent runtime permits. If indicators are unavailable, say so plainly and stay within the runtime's normal concurrency limits; never claim that usage was monitored or capped.
- Do not install monitoring packages, launch persistent monitors, create artificial load, or consume memory just to use the machine. Do not kill unrelated processes or change system-wide settings to free capacity.
- Delegate to a GPU or NPU only when the available agent/runtime explicitly supports that placement and the task benefits from it. A delegated agent is not automatically GPU/NPU accelerated. Do not invent accelerator capacity or run workload benchmarks just to occupy hardware.
- Work through files and supported development tools. Do not move the mouse, take control of the desktop, or interrupt the user's interaction with the computer.
- Use only delegation mechanisms and agent slots exposed by the current harness. If delegation is unavailable, proceed directly and keep the plan proportionate; never imply that agents are running when they are not.
- Keep the coordinator's context lean: send workers compact task briefs, request concise results, and retain only decisions, interfaces, integration notes, and blockers. When the harness exposes token usage and has enough context, aim to stay well below roughly 100,000 tokens in the coordinator; use a lower practical limit when the model's window is smaller. Never claim precise token accounting when the harness does not expose it.
- Respect project instructions, user approvals, and safety requirements. Parallelism does not authorize external side effects, destructive operations, or changes outside the requested scope.

## Delegation brief

For each workstream, provide:

```text
Goal: the independent result needed
Context: only the relevant project facts and paths
Ownership: files or surface this worker may change
Contract: shared API, visual direction, or assumptions to preserve
Done when: observable deliverable and concise handoff
```

Prefer a small number of coherent slices over a swarm of overlapping agents. A worker doing reconnaissance should return the useful architecture, constraints, and likely seam, not a repository-wide inventory. Implementation workers should avoid shared files unless the coordinator has explicitly assigned ownership.

## Example

For a prototype inventory page, first establish the existing app entry point and a small shared item shape. If the repository and available slots make the slices independent, delegate (1) a quick read-only scan for the app's page and styling conventions, (2) the inventory data/view-model slice in its owned files, and (3) the page presentation in separate owned files against the agreed item shape. Integrate the pieces in the main thread, run the page if the project provides a simple local launch path, and report any unverified behavior. If the project has no delegation tools or only one coherent change, build it directly instead.

## Red flags

- More workers than independent workstreams, or multiple workers editing the same files without an explicit owner.
- Treating 85% CPU or 90% memory as a utilization goal.
- Claiming resource measurements, GPU/NPU placement, agent communication, or parallel execution that the harness did not provide.
- Using the user's computer in a way that blocks their control or consumes resources without advancing the requested artifact.
- Spending the prototype budget on exhaustive verification or polish instead of making the central path tangible.
