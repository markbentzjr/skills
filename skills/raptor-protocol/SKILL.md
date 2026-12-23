---
name: raptor-protocol
description: Raptor Protocol - improves any product, process, or system by running it through five steps in strict order (question requirements, delete, simplify, accelerate, automate). Use when the user wants to improve, streamline, fix, or scale a product, process, or system, or says "Raptor Protocol", "Order 66 this", "make this less dumb", "Kessel Run my workflow", or "Droid Army". Not for diagnosing an ordinary code bug.
argument-hint: "<product, process, or system to improve>"
---

# Raptor Protocol

*Jedi Mind Trick it, Order 66 it, Raptor Cut it, Kessel Run it, Droid Army it.*

## Rules

- Always run the steps in order. Each one shrinks what the next has to touch.
- If the user jumps to automation first, push back with "Anakin warning: you're skipping steps." Then start at step 1.
- If the goal is unclear, ask for it before starting. State it as an outcome ("the shop builds from a correct BOM"), not as the current solution ("the BOM spreadsheet gets filled in").
- Before step 1, list every part or step that exists today from the real files, code, drawings, or records. Mark unmeasured times and costs `unknown`.
- Use the step names as headings and keep the jokes there. Findings stay plain and specific.

## 1. Jedi Mind Trick (make requirements less dumb)

*"These are not the requirements you're looking for."*

- List every requirement and tie each one to a named person, not a department. For a code, contract, or customer spec, cite the exact clause as well.
- Ask "Why does this exist?" and "Does it truly serve the goal?"
- Rewrite or drop requirements that are outdated, assumed, or inherited.
- Scrutinize smart people's requirements the most, because they get questioned the least. That includes the user's.
- Safety, code, listing (NEC, UL 508A), and contract requirements stay binding until whoever has authority changes them. Read the actual clause: the remembered version is often stricter than the written one.

Done when every requirement has an owner, a reason, and a verdict: `keep`, `rewrite`, or `drop`. Write `owner unknown` rather than guessing a name, and raise it with the user.

## 2. Order 66 (delete)

*"Execute Order 66."*

- Remove every part, step, or process not needed to reach the goal.
- Test each item: "If this vanished, would the goal still be met?" If yes, it goes. "Just in case" does not save it.
- Delete aggressively. If you don't add back about 10% of what you cut, you didn't cut enough. Never invent add-backs to hit the number.
- Check for real use (callers, readers, orders, rejections) first. If use is unknown, ask.

Done when every item has a `keep`, `rewrite`, or `drop` verdict. Each `keep` or `rewrite` names the requirement it serves; check real use before proposing `drop`.

## 3. Raptor Cut (simplify or optimize)

*Raptor 1 to Raptor 3: more thrust, far fewer parts.*

- Only touch what survived Order 66.
- Never optimize something that shouldn't exist. If a Keep reason no longer holds, send the item back to Order 66.
- Reduce what remains to fewer steps, handoffs, and parts.
- For code, remove duplicate paths and unnecessary recursion only when the surviving requirement and behavior stay satisfied.

Done when every survivor has a simpler version or is marked already simple.

## 4. Kessel Run (accelerate cycle time)

*Less than twelve parsecs.*

- Find bottlenecks, waiting time, and slow feedback loops. Fix the one that limits the whole cycle first, then look again, because the limit moves.
- Parallelize independent work only when its dependencies allow it; keep the five protocol stages in order.
- Measure whether parallel or iterative work is faster before claiming a gain. Do not assume recursion or concurrency is inherently better.
- Shorten the time from idea to result.

Done when the whole cycle has a before and after, each labeled measured or estimated.

## 5. Droid Army (automate)

*"Roger, roger."*

- Automate last, and only what has already been questioned, cut, simplified, and sped up.
- Pick repetitive, stable steps. Keep a person on judgment calls, and make failures visible.

Done when every surviving step is marked automate or leave manual, with the reason. No droids needed is a valid result.

## Making the changes

For analysis or a plan, stop at the report. If the user asked for the changes themselves, make them in step order and check that the goal still holds after each step. Get explicit approval before dropping a requirement or making a deletion that is hard to undo, and keep a way to restore what was cut.

## Findings and actions

- Raptor is a method for evaluating and improving a system, not a replacement for that system's requirements or design specification.
- Give every actionable finding a stable ID, its originating step, evidence, why it matters, a verdict, and one concrete proposed action.
- A proposed action is a recommendation, not a specification change or permission to implement it. Keep the current requirement until its named owner or other authorized person approves a rewrite or drop.
- If a finding needs no change, say so and mark its action `No change`; do not invent work to fill the table.
- When one finding needs multiple independently selectable changes, give each action its own ID and row.

## Output format

1. **Goal:** a short statement.
2. **Table:** one row per finding/action. Use only `keep`, `rewrite`, or `drop` in the verdict column. Put `-` in the last three columns for dropped items.

   | ID / Step | Item or finding | Why it exists (owner, reason, source) | Verdict | Proposed action | Simplified version | Speed-up | Automation candidate |
   |---|---|---|---|---|---|---|---|

   Include the owner in "Why it exists". Label expected gains as measured or estimated and identify their basis. List open questions with the person who can answer them, or `owner unknown`.
3. **Summary:** what was cut, what changed, what was added back, and the expected gain.

## Choose what to do

After an analysis or plan, ask:

> What should I do with the proposed actions?
> 1. Implement all action IDs for this goal, including dependent follow-on actions found during re-runs.
> 2. Implement only the action IDs I specify, plus changes required to implement those actions safely.
> 3. Implement none; leave this as a report.

Option 1 authorizes recommendations and their direct consequences within the stated goal, not unrelated improvements. Option 2 does not authorize independent follow-on recommendations. Neither option replaces separate exact approval for protected engineering writes, publication, or a hard-to-undo deletion. If the user already explicitly authorized a specific implementation scope, do not ask them to approve that same scope again. Do not assume that a broad request to improve something authorizes every recommendation. If the choice or selected IDs are unclear, stop at the report and ask.

## Apply and re-run

- Implement only the selected action IDs, in step order. An action that drops a requirement or makes a hard-to-undo deletion still needs the explicit approval described above, plus a recovery path.
- Treat findings as a dependency chain, not isolated patches. Identify the earliest step whose conclusion or input changes, apply the authorized change, then re-run that step and every later step in order. A step 1 requirement change restarts steps 1-5; a step 3 simplification restarts steps 3-5.
- Use each re-run to inspect the changed system, not just to confirm the original finding. Example: if a test is run twice because a requirement demands duplicate execution, question and get approval for that requirement at step 1. Re-run steps 1-5; if the approved rewrite makes duplicate code unnecessary, remove it at step 2, simplify the remaining code at step 3, assess the bottleneck and independent parallel work at step 4, and automate stable inputs last at step 5.
- If a later check invalidates an earlier conclusion, restart from the earliest affected step. Keep unaffected earlier work; do not restart the whole protocol without a changed dependency.
- Give cascaded recommendations new IDs. Under option 1, continue with direct, in-goal consequences; under option 2, stop before independent follow-on work and ask whether to expand scope.
- Finish when authorized changes and their direct consequences are implemented, affected later steps have been rechecked, and a full pass finds no further in-scope action. Report implemented IDs, re-run steps, remaining blockers, and any unselected recommendations. Label gains measured or estimated; never promise a numeric multiplier without evidence.
