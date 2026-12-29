# Archive website: cleanup or speedup?

Example request: "Clean up the files so the next researcher can continue.
Are there hundreds of unused files? Would putting the research tool on the
website help?"

Treat file organization as an implementation request. The website question
asks for a recommendation, not a deployment. A useful answer here is to show
readers the unresolved questions and keep the maintenance tool local.

Inventory first. Trace one real question from the canonical record through
its citations, originals and working session to the page. Use the build's
input list, not an old output directory. Count tracked files, ignored local
work, build inputs and actual page requests separately. They overlap.

Use only the row for the stage reached. The figures are one example, not
targets or defaults.

| Stage | Decision in this case |
| --- | --- |
| 1. Requirements | Keep source provenance, recovery copies, privacy and visible uncertainty. The family wants to read open questions; maintainers need to check files. Those are different tasks. |
| 2. Delete | The build selects 119 of 713 curated files. Report 594 **not bundled**, not 594 unused. Check citations, sidecars, scripts and recovery paths. Equal hashes show equal bytes, not interchangeable roles. Keep evidence when use is unknown. |
| 3. Simplify | Group old snapshots outside routine searches. Keep the live question list in one place. Give the next researcher the record ID, what was checked, the blocker and the next source. |
| 4. Measure | Repeat the same person-ID search with the same scope. Matching files fell from 49 to 4. That is less search noise. Moving files reclaimed no space; page speed and research time remain unknown. |
| 5. Automate | Check broken references and build inputs read-only. Leave identity decisions and publication to people. Make a failed check name the record or path. |

For approved moves, record old and new paths, check for collisions, keep
related files together, repair callers and compare hashes. Test the normal
entry points and a representative question. To undo, check the original
path is still free, reverse the move and restore its references.

Example handoff: "Parentage remains open. Two census entries report
birthplaces, not names. The marriage index identifies the couple. Check the
original application for parents' names. If access is blocked, record that
instead of reporting that the names are absent."

## Worked review before cleanup

Prompt: "Raptor Protocol, review only. Can we delete the 594 files outside
the website build? Check whether readers can still follow the citations."

Example response for the original inventory:

> **Goal:** Identify removable files without losing the evidence behind citations.
>
> **Stage:** 1. No action. 2. Order 66. Steps 3-5 not assessed. No changes made.
>
> Keep: Original records, local notes and the ability to trace claims.
>
> ### 1. Keep the 594 unbundled files
>
> The build selects 119 of 713 curated files. Other research uses are unknown.
> There is no evidence that the remaining files are disposable.
>
> ### 2. Rewrite two broken links
>
> Two citations point to local notes the build excludes. Show the summaries
> on the site and keep the original links in the local archive.
>
> **Evidence:** Build input list; source URL fields compared with the generated site.
