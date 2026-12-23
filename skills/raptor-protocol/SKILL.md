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

Done when every requirement has an owner, a reason, and a verdict: keep, rewrite, or drop. Write `owner unknown` rather than guessing a name, and raise it with the user.

## 2. Order 66 (delete)

*"Execute Order 66."*

- Remove every part, step, or process not needed to reach the goal.
- Test each item: "If this vanished, would the goal still be met?" If yes, it goes. "Just in case" does not save it.
- Delete aggressively. If you don't add back about 10% of what you cut, you didn't cut enough. Never invent add-backs to hit the number.
- Check for real use (callers, readers, orders, rejections) first. If use is unknown, ask.

Done when every item is marked Keep or Delete, and each Keep names the requirement it serves.

## 3. Raptor Cut (simplify or optimize)

*Raptor 1 to Raptor 3: more thrust, far fewer parts.*

- Only touch what survived Order 66.
- Never optimize something that shouldn't exist. If a Keep reason no longer holds, send the item back to Order 66.
- Reduce what remains to fewer steps, handoffs, and parts.

Done when every survivor has a simpler version or is marked already simple.

## 4. Kessel Run (accelerate cycle time)

*Less than twelve parsecs.*

- Find bottlenecks, waiting time, and slow feedback loops. Fix the one that limits the whole cycle first, then look again, because the limit moves.
- Run steps in parallel where possible.
- Shorten the time from idea to result.

Done when the whole cycle has a before and after, each labeled measured or estimated.

## 5. Droid Army (automate)

*"Roger, roger."*

- Automate last, and only what has already been questioned, cut, simplified, and sped up.
- Pick repetitive, stable steps. Keep a person on judgment calls, and make failures visible.

Done when every surviving step is marked automate or leave manual, with the reason. No droids needed is a valid result.

## Making the changes

For analysis or a plan, stop at the report. If the user asked for the changes themselves, make them in step order and check that the goal still holds after each step. Get explicit approval before dropping a requirement or making a deletion that is hard to undo, and keep a way to restore what was cut.

## Output format

1. **Goal:** a short statement.
2. **Table:** one row per item. Put `-` in the last three columns for deleted items.

   | Item | Why it exists | Keep/Delete | Simplified version | Speed-up | Automation candidate |
   |---|---|---|---|---|---|

   Include the owner in "Why it exists".
3. **Summary:** what was cut, what changed, what was added back, and the expected gain. Say what the gain is based on, and list any open questions with the person who can answer them.
