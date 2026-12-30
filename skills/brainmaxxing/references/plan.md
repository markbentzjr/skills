# Plan

Write a phased implementation plan into `brain/plans/`. The plan is the deliverable; do not implement it.

## Triage

Do not create a plan for a trivial one- or two-file change with an obvious approach. Say that direct implementation is more appropriate and stop.

Use this workflow when the change spans multiple files, introduces architecture, has unclear scope, has multiple plausible approaches, or the user explicitly asks for a brain-backed plan.

## Steps

1. Read `brain/principles.md`, then every linked principle relevant to the task. Read fresh files rather than relying on memory.
2. Resolve scope. Ask only when intent cannot be inferred. Capture explicit exclusions and what "done" means.
3. Explore the codebase. For small, obvious contexts, direct reads are fine. For broad exploration, use parallel `subagent_explore` agents with fresh context and disjoint areas.
4. Check available skills for domain guidance and invoke those that clearly apply.
5. Choose the design. For architectural decisions, compare two or three viable approaches in the overview and state why the chosen one wins.
6. Write the plan under `brain/plans/NN-slug/` or as a single `brain/plans/NN-slug.md` for small plans. Use the next available number.
7. Update `brain/plans/index.md` with a wikilink to the overview.
8. Present the phases and stop.

## Overview requirements

- Context: problem and why now
- Scope: included and explicitly excluded
- Constraints: platform, dependency, compatibility, safety, or pattern constraints
- Applicable skills: names implementers should invoke
- Phases: ordered `[[plans/NN-slug/phase-1-name]]` links
- Verification: project-level static and runtime checks

## Phase requirements

Each phase must be small and independently verifiable:

- one function/type plus tests, one bug fix, or at most two or three closely related files
- `Back to [[plans/NN-slug/overview]]`
- goal
- high-level changes by file or subsystem
- key data structures or interfaces, sketched in one line each
- static verification and runtime proof

Prefer more small phases over a few large ones. Infrastructure and shared types come before features. Each phase should read like a senior-engineer brief, not pseudocode.
