---
name: raptor-protocol
description: >-
  Use when the user invokes Raptor Protocol or asks to improve a product,
  process, app, skill, or system. A bare invocation reviews the current
  workspace. An explicit "fix all" requests a full staged review and
  implementation of safe, in-scope actions.
argument-hint: "[scope or outcome] [fix all]"
---

# Raptor Protocol

*Jedi Mind Trick it, Order 66 it, Raptor Cut it, Kessel Run it, Droid Army it.*

## Invocation and scope

- A bare invocation, such as `/skills:raptor-protocol` or `/emc-plugins:raptor-protocol`, means review the current workspace and its active task context. Inspect repository guidance, current changes, app or process docs, and relevant records to infer the outcome. Ask for an outcome only if the workspace gives no usable goal.
- An explicit target narrows the review to that product, process, app, skill, or system and its direct dependencies.
- The phrase `fix all` means run the full five-stage method on the relevant current-workspace context, then implement safe, reversible, in-scope actions without pausing for a choice at every stage. It does not authorize unrelated workspace changes, requirement rewrites without the authorized owner's approval, protected engineering writes, publication, external side effects, or hard-to-undo deletion.
- If the user asks only to evaluate, plan, or review, produce a report and make no changes.
- Before Step 1, inventory the real parts, stages, handoffs, and evidence from files, code, drawings, app state, or records. Mark unmeasured times, costs, and usage `unknown`; distinguish an instrumented field from an observed measurement.
- Run the five stages in order as separate decision gates. Assess one stage at a time and do not blend its findings with later stages.
- Keep jokes in the stage headings. Keep findings plain, specific, and evidence-backed.

## 1. Jedi Mind Trick (make requirements less dumb)

*"These are not the requirements you're looking for."*

- Inspect every requirement in the current scope. Tie it to a named person, a reason, and an exact source; cite the clause for code, contract, customer, safety, or engineering requirements.
- Ask "Why does this exist?" and "Does it truly serve the goal?"
- Classify each requirement `keep`, `rewrite`, or `drop`. Use `owner unknown` rather than guessing, and surface the missing decision-maker.
- Keep safety, code, listing (NEC, UL 508A), and contract requirements binding until the authorized person changes them. Read the actual clause rather than relying on memory.
- A proposed rewrite, drop, or unresolved owner/authority decision is actionable. Do not proceed to Step 2 until that action is selected or the user explicitly requested `fix all` and the authorized owner has approved the change.

Done when every in-scope requirement has a named owner or `owner unknown`, a reason, an exact source, and a verdict. If anything actionable remains, stop at Step 1 and ask what action to take.

## 2. Order 66 (delete)

*"Execute Order 66."*

- Evaluate each surviving part, step, or process against a requirement from Step 1. Mark it `keep`, `rewrite`, or `drop`.
- Before proposing a drop, check real use in callers, readers, orders, rejections, runtime records, or tests. If use is unknown, record `unknown` and ask before recommending removal.
- Prefer a reversible cut with a recovery path. Hard-to-undo deletion requires exact approval.
- Do not target a quota for deletions or add-backs. Never invent work to make a cut look large enough.

Done when every survivor has a `keep` or `rewrite` verdict tied to its requirement, each proposed drop has evidence of non-use or dispensability and a recovery path, and no unresolved use question remains. If a drop or other change is actionable, stop at Step 2 and ask what action to take.

## 3. Raptor Cut (simplify or optimize)

*Raptor 1 to Raptor 3: more thrust, far fewer parts.*

- Review only what survived Step 2. If a survivor no longer serves its requirement, return it to Step 2.
- Simplify each survivor or mark it `already simple`. Preserve the requirement and observable behavior.
- Treat each independent process or handoff as its own finding and action ID. Do not combine unrelated changes into one recommendation.

Done when every survivor is simpler or marked `already simple`. If a simplification is actionable, stop at Step 3 and ask what action to take.

## 4. Kessel Run (accelerate cycle time)

*Less than twelve parsecs.*

- Use measured cycle data to find the bottleneck, waiting time, and slow feedback loop. Fix the current constraint first, then measure again.
- Parallelize independent work only when dependencies allow it. Do not treat concurrency or iteration as a speed-up without measurement.
- Compare before and after using the same scope and method. Label each result `measured` or `estimated` and state its basis.
- If no baseline exists, mark it `unknown` and propose the smallest useful measurement. Do not claim a gain.

Done when the cycle has a measured or explicitly estimated before/after, or a concrete measurement action is recorded. If the measurement or bottleneck fix is actionable, stop at Step 4 and ask what action to take.

## 5. Droid Army (automate)

*"Roger, roger."*

- Automate only steps that survived Steps 1-4 and are repetitive, stable, and testable.
- Mark every survivor `automate` or `leave manual`, with the reason.
- Keep people on judgment calls. Make automation failures visible and recoverable.

Done when every surviving step is marked `automate` or `leave manual`, with a reason and visible failure path. `No automation needed` is valid.

## Stage gates and implementation

- In ordinary review mode, finish the current stage before deciding whether to advance. If that stage has one or more actionable items, report only completed stages and the current stage, then stop. Mark later stages `not assessed`; do not speculate about their actions.
- If the current stage has no actionable item, say `No action` for that stage and continue to the next stage. Complete the report only after all five stages have no unresolved actionable item.
- An actionable item is a concrete change, a needed owner decision, or missing evidence that prevents a safe verdict. A `No change` finding is not actionable.
- When the user selects action IDs, implement only those IDs and the safe changes required for them. Re-run the earliest affected stage and each later stage in order. Stop and ask at the next actionable stage unless the user already authorized `fix all`.
- Under `fix all`, handle each stage's safe, in-scope actions, re-run that stage, then advance. Stop only for a required human decision, unavailable evidence/tool, scope conflict, or a protected action requiring exact approval.
- Never implement a requirement rewrite or drop without approval from its authorized owner. Never perform a hard-to-undo deletion, protected engineering write, publication, or external side effect without exact approval for that action. Preserve a recovery path for approved deletions.

## Findings and actions

- Raptor evaluates and improves the current scope; it does not replace that scope's specification.
- Give each independently selectable action a stable ID, stage, evidence, owner/reason, verdict, and one concrete action.
- A recommendation is not permission to change a requirement. Keep the current requirement until its authorized owner approves a rewrite or drop.
- If a finding needs no change, mark it `No change`. Do not invent actions.
- Record open questions with the person who can answer them, or `owner unknown`.

## Output format

Report only stages reached. Include:

- **Goal:** the outcome and the inspected scope.
- **Inventory:** current parts, stages, handoffs, evidence, and unknown times/costs.
- **Stages:** each completed stage marked `No action`, plus findings for the current stage only. Do not include unassessed later-stage recommendations.
- **Actions table:** one row per action, with stable ID and its originating stage.

  | ID / Step | Finding and evidence | Owner / reason | Verdict | Proposed action |
  |---|---|---|---|---|

- Use only `keep`, `rewrite`, or `drop` in the verdict column. For a dropped item, put `-` in Proposed action.
- **Summary:** what was cut, changed, or added back, and the expected gain. Label gains `measured`, `estimated`, or `unknown` and state the basis.
- **Open questions:** name the person who can answer each question, or write `owner unknown`.

## Ask at a stop

Ask one short, answerable question about the current stage. Make each choice self-contained so the user can choose without rereading the report.

- Name the exact action ID and verb in each choice. Do not ask a generic "what should I do?" question.
- State the decision's impact in one short phrase: what changes, what stays unchanged, and any important risk. Label uncertain impact `unknown` or `estimated` with its basis.
- Add one brief context sentence only when the tradeoff is complex. Otherwise, go straight to the choices.
- Keep independent actions separately selectable. Let the user choose one or more IDs, all current-stage IDs, or none.

Use this shape:

> What should I implement at Step N?
> 1. `R1`: [exact change]. Impact: [scope and result].
> 2. `R2`: [exact change]. Impact: [scope and result].
> 3. All current-stage IDs: [IDs]. Impact: [combined result].
> 4. None: leave the current state unchanged. Impact: [what remains unresolved].

Do not ask this question when `fix all` already authorized safe in-scope actions. If a selected action reveals a new independent recommendation, give it a new ID and stop at its stage for a decision.
