# Arena

Open a todolist with one entry per phase (Frame, Fan out, Cross-judge, Pick, Graft, Verify) before launching anything.

## Phase A: Frame

Every candidate gets the same prompt, so the prompt is the contract.

1. State the artifact each candidate is producing.
2. Derive the rubric, 3-6 concrete gradeable criteria for what success looks like on *this* task. It is the picker's tool in Phase D. Candidates only see the task.
3. Pick the runner seats. Default to three independent candidates. When the optional `pstack-panel-a`, `pstack-panel-b`, and `pstack-panel-c` profiles are available, use them for the first three seats. Otherwise use the implementation delegate profile (`pstack:poteto-agent` when locally available, else `subagent_general`) and assign each seat a distinct design lens or constraint; independent lenses replace vendor diversity. Keep at least two runners. Spawn more for multiple design directions, and repeat a seat when the work is generation-bound, not judgment-sensitive. Route each subagent per the Subagents section of the **poteto-mode** skill.
4. Give each candidate its own output location (a git worktree where possible, otherwise an approved per-candidate temporary directory outside the shared checkout), per the **separate-before-serializing-shared-state** principle skill.

## Phase B: Fan out

Spawn all N subagents with `run_subagent` and `is_background: true`, then collect them with `read_subagent`. Each brief is self-contained: the task, the path to the shared grounding, its own output path, and instructions to produce the artifact and a short rationale naming the alternatives it considered and what it rejected.

If a candidate produces no output, proceed with N-1 and note the dropout.

## Phase C: Cross-judge

After all Phase B candidates complete, spawn one judge with `run_subagent` and `is_background: true`. Use `pstack-deep` when available, otherwise `subagent_explore`. Give it fresh context and none of the parent's impressions; it must not write files. While you read in Phase D, the judge scores each candidate, by path label, on each rubric criterion and recommends a base. The judge never sees a profile or model name, only path labels.

## Phase D: Pick a base

Read every candidate end to end before picking. Score each against the rubric criterion by criterion, not on holistic feel, and compare with the cross-judge when Phase C ran one. Agreement on the base confirms the pick. Disagreement means one of you is biased or the rubric was ambiguous. Read both rationales before deciding.

Pick the base a future maintainer can extend most easily without breaking invariants. When two feel tied, prefer the cleaner boundary or smaller API, per the Laziness Protocol.

## Phase E: Graft

Walk each losing candidate once more for what is worth porting into the base, usually one or two things per candidate, not most of it. Fold each graft in by hand, per the **redesign-from-first-principles** principle skill, so the result stays coherent under one mental model. Don't paste mechanically.

If the candidates converge on one shape, that is strong agreement. Note it and ship the consensus shape. No graft is needed. If they wildly diverge, Phase A was under-specified. Reframe and re-run rather than averaging the divergence.

## Phase F: Verify

Verify the synthesized artifact like any other output, per the **prove-it-works** principle skill. If verification finds a problem the arena missed, either Phase A was wrong (re-frame and re-run) or a candidate caught it and you missed the graft (go back to Phase E). Don't paper over it.

## Outputs

One synthesized artifact, with a short synthesis note alongside naming the base and why, the cross-judge's verdict or that Phase C skipped the judge, each graft with its source candidate, what was rejected and why, any convergence or dropouts, and the verification result.
