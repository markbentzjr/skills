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
- If the user asks only to evaluate, plan, or review, use `review-only` mode: make no changes, follow the stage gates, and close with the reached stage plus unresolved items. Do not ask what to implement. If missing facts block a safe verdict, ask only for the missing facts, retain answers already given, and close with the blocker if it remains unresolved.
- Use `implementation` mode only when the user asks for changes or selects action IDs. Stage-gate approval prompts apply only in this mode.
- Before Step 1, inventory the real parts, stages, handoffs, and evidence from files, code, drawings, app state, or records. Mark unmeasured times, costs, and usage `unknown`; distinguish an instrumented field from an observed measurement.
- Run the five stages in order as separate decision gates. Assess one stage at a time and do not blend its findings with later stages.
- Keep a short joke in every reached stage heading. Keep serious findings plain, specific, and evidence-backed. For an especially egregious non-safety failure, add one separate `Joke (not a finding):` line addressed to the user. Never joke about injury, safety events, legal or code violations, customer harm, or the person affected.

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
- In `review-only` mode, that stop is the end of the report, not a request for implementation approval. State that no changes were made and list unresolved items without asking the user to select action IDs.
- If the current stage has no actionable item, say `No action` for that stage and continue to the next stage. Complete the report only after all five stages have no unresolved actionable item.
- An actionable item is a concrete change, a needed owner decision, or missing evidence that prevents a safe verdict. A `No change` finding is not actionable.
- When the user selects action IDs, implement only those IDs and the safe changes required for them. Re-run the earliest affected stage and each later stage in order. Stop and ask at the next actionable stage unless the user already authorized `fix all`.
- When a user answers only part of a multi-part question, record the answered parts and ask only for the remaining blocker. Do not repeat a resolved question.
- Under `fix all`, handle each stage's safe, in-scope actions, re-run that stage, then advance. Stop only for a required human decision, unavailable evidence/tool, scope conflict, or a protected action requiring exact approval.
- Never implement a requirement rewrite or drop without approval from its authorized owner. Never perform a hard-to-undo deletion, protected engineering write, publication, or external side effect without exact approval for that action. Preserve a recovery path for approved deletions.

## Findings and actions

- Raptor evaluates and improves the current scope; it does not replace that scope's specification.
- Give each independently selectable action a stable ID, stage, evidence, owner/reason, verdict, and one concrete action.
- A recommendation is not permission to change a requirement. Keep the current requirement until its authorized owner approves a rewrite or drop.
- If a finding needs no change, mark it `No change`. Do not invent actions.
- Record open questions with the person who can answer them, or `owner unknown`.

## Output format

Default to a concise report. Include only:

- **Goal:** one sentence naming the outcome and scope.
- **Stage:** reached stage(s) only; mark later stages `not assessed`.
- Up to three highest-impact findings from the reached stage, with stable IDs and evidence.
- **Unresolved decisions:** only decisions or missing facts that block the next step.

Keep the inventory internal. Include a brief inventory fact only when it explains a finding. If more than three findings remain, report the number omitted and retain their IDs under unresolved decisions. Do not repeat evidence already reported in an earlier turn.

Use `keep`, `rewrite`, or `drop` for requirement and survivor verdicts. Put `-` in the proposed action for a dropped item. State gains as `measured`, `estimated`, or `unknown` with a short basis. Separate any joke from the findings and label it `Joke (not a finding):`.

## Ask at a stop

Use stop questions only in `implementation` mode. Ask one short, answerable question about the current stage, with self-contained choices.

- Name the exact action ID and verb in each choice. Do not ask a generic "what should I do?" question.
- State the decision's impact in one short phrase: what changes, what stays unchanged, and any important risk. Label uncertain impact `unknown` or `estimated` with its basis.
- Add one brief context sentence only when the tradeoff is complex. Otherwise, go straight to the choices.
- Keep independent actions separately selectable. Let the user choose one or more IDs, all current-stage IDs, or none.
- If the user selects `None`, close with the unchanged state and remaining blockers. Do not reopen the same choice.
- If the user answers only part of a choice question, retain that answer and ask only about what is still missing.

Use this shape:

> What should I implement at Step N?
> 1. `R1`: [exact change]. Impact: [scope and result].
> 2. `R2`: [exact change]. Impact: [scope and result].
> 3. All current-stage IDs: [IDs]. Impact: [combined result].
> 4. None: leave the current state unchanged and close this decision. Impact: [what remains unresolved].

Do not ask this question when `fix all` already authorized safe in-scope actions. If a selected action reveals a new independent recommendation, give it a new ID and stop at its stage for a decision.
