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
- Use `implementation` mode only when the user asks for changes or chooses a concrete proposed change. Stage-gate approval prompts apply only in this mode.
- Before Step 1, inventory the real parts, stages, handoffs, and evidence from files, code, drawings, app state, or records. Mark unmeasured times, costs, and usage `unknown`; distinguish an instrumented field from an observed measurement.
- Run the five stages in order as separate decision gates. Assess one stage at a time and do not blend its findings with later stages.
- Put at most one brief joke in a reached stage heading. Keep findings plain; never joke about injury, safety events, legal or code violations, customer harm, or an affected person.

## 1. Jedi Mind Trick (make requirements less dumb)

*"These are not the requirements you're looking for."*

- Inspect every requirement in the current scope. Tie it to a reason and an exact source; cite the clause for code, contract, customer, safety, or engineering requirements.
- Record the minimum decision authority sufficient for the decision at hand. The documented scope authority (often the requesting user in a single-user or local scope) may decide ordinary product/process questions.
- Require an identifiable authorized person or role with evidence of authority in this scope before changing safety, code, listing, contract, customer, or engineering requirements or accepting output against those requirements. Never guess; use `owner unknown` when no sufficient authority is evident.
- Ask "Why does this exist?" and "Does it truly serve the goal?"
- Classify each requirement `keep`, `rewrite`, or `drop`; never treat a missing owner as proof that the requirement is unnecessary.
- Keep safety, code, listing (NEC, UL 508A), and contract requirements binding until the authorized person changes them. Read the actual clause rather than relying on memory.
- A proposed rewrite or drop is actionable. Missing authority is actionable only when it prevents a required acceptance, rewrite, drop, or safe verdict; otherwise carry it as a limitation and continue the factual review.

Done when every in-scope requirement has a reason, an exact source, a verdict, and either sufficient decision authority or `owner unknown`. Stop at Step 1 when a proposed rewrite/drop or required acceptance needs an authority decision, or when missing authority/evidence prevents a safe verdict; review-only reports the blocker, while implementation asks for the specific decision. Otherwise continue with the authority limitation recorded.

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
- Treat each independent process or handoff as its own finding. Do not combine unrelated changes into one recommendation.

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
- An actionable item is a concrete change, a decision required for that change or acceptance, or missing evidence that prevents a safe verdict. Unknown authority alone is a limitation, not an actionable item, when no decision depends on it. A `No change` finding is not actionable.
- When the user chooses a proposed change, implement only that change and safe work required for it. Re-run the earliest affected stage and each later stage in order. Stop at the next actionable stage unless the user already authorized `fix all`.
- When a user answers only part of a multi-part question, record the answered parts and ask only for the remaining blocker. Do not repeat a resolved question.
- Under `fix all`, handle each stage's safe, in-scope actions, re-run that stage, then advance. Stop only for a required human decision, unavailable evidence/tool, scope conflict, or a protected action requiring exact approval.
- Never implement a requirement rewrite or drop without approval from its authorized owner. Never perform a hard-to-undo deletion, protected engineering write, publication, or external side effect without exact approval for that action. Preserve a recovery path for approved deletions.

## Findings and actions

- Raptor evaluates and improves the current scope; it does not replace that scope's specification.
- Keep the internal assessment complete, but report only changes and decisions. Put unchanged requirements in one short `Keep:` line, if useful.
- A recommendation is not permission to change a requirement. Keep the current requirement until its authorized owner approves a rewrite or drop.
- If a finding needs no change, mark it `No change`. Do not invent actions.
- Track decision authority internally. In the report, group decision-blocking unnamed or unknown owners once under `Owner: unassigned`; mention non-blocking authority limitations only when they affect confidence.

## Output format

Cap reports at about 150 words; exceed that only to state a distinct blocker or required approval boundary. Include only:

- **Goal:** one sentence.
- **Stage:** reached stage(s); mark later stages `not assessed`.
- One `Keep:` line for unchanged rules, only when useful.
- Numbered `###` headings for each blocker or change. Phrase each as the decision needed; give detail only for actionable items.
- One final **Evidence:** line containing all citations.

Do not assign findings or actions IDs such as `R1`. State **Owner: unassigned** once when it blocks a decision, not once per finding. Keep evidence out of the finding text and put citations together in the footer.

Use `keep`, `rewrite`, or `drop` when a verdict matters. Put `-` for a dropped item. Label gains `measured`, `estimated`, or `unknown` with a short basis.

## Ask at a stop

Use stop questions only in `implementation` mode. Ask one direct, answerable question about the exact decision blocking the current stage.

- Make each numbered choice a concrete decision or change, in bold, with its brief impact. Do not use action IDs or generic choices.
- Keep independent decisions separately selectable. Include `None` only when leaving the current state unchanged is a real option.
- If the user selects `None`, close with the unchanged state and remaining blockers. Do not reopen the same choice.
- If the user answers only part of a choice question, retain that answer and ask only about what is still missing.

Use this shape:

> **Decision:** [the specific missing approval or change]
> 1. **[Choose or approve the concrete option].** Impact: [brief result].
> 2. **[Choose another option, if applicable].** Impact: [brief result].
> 3. **Leave unchanged.** Impact: [what remains blocked].

Do not ask when `fix all` already authorized safe in-scope actions. If a selected change reveals a new independent recommendation, state it plainly and stop at its stage for a decision.
