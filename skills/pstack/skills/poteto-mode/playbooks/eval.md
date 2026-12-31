### Eval

**You own the experiment design. Plan, blind, run, synthesize.** Scale the design to the change: skip full evals for mechanical fixes, and use only the controls that can change the merge decision.

**Non-negotiables for blinding:**

- No `eval`, `test`, `judge`, `experiment`, `rubric`, `score`, `compare`, `benchmark`, `candidate`, or `arena` in any directory, file, or prompt the candidate sees.
- The candidate prompt looks like an organic user request. State the goal, not the meta.
- No chain-eliciting cues. Don't ask the candidate to list which skills, principles, or files they applied. Ask for design notes generally and grade chain-following from code shape, not self-report.
- Sanitize directory and slug names. Use project-shaped names a user might pick.
- Don't tell the candidate other candidates exist.
- The judge can know it's judging but sees outputs by sanitized label only, never by model name.
- Comparing two variants: one judge scores both sets in a single pass on one scale, blind to which set each output came from. For pairwise judging, swap A/B order across two passes (count order flips as ties) to cancel position bias, and check whether winners are simply longer (verbosity bias).

**Steps:**

1. **Frame and preregister.** Freeze the variants, tasks, grading checks, exclusion rule, and promote threshold before running. Pair the variant against an unmodified control arm on identical cells: same task, same subagent routing, same prompt. Add a negative-control task when the edit could over-trigger or bloat unrelated work. For multi-part edits, run an ablation (minimal subset or leave-one-out) so dead clauses do not ride along. Define deterministic behavioral checks first; write a 3-6 criterion rubric only for subjective dimensions a judge must score, and hold both back from candidates.
2. **Set up sanitized environments.** Per-candidate working dir with the variant in place. Plant any context an organic task would have: a project skeleton, the skills the candidate would naturally read.
3. **Author organic prompts.** Use what a user would type. No leakage of what's being measured. Pilot baseline once to rule out ceiling or floor effects before scaling up.
4. **Spawn N parallel candidates** per the **arena** skill's Phase B. Each is a fresh independent subagent working in its own sanitized dir with the same prompt per cell. Both arms of a cell use identical routing, so the comparison stays paired. There is no per-call model selection here; when the optional `pstack-panel-*` profiles exist you may additionally block cells by profile as a model proxy, otherwise the model axis goes uncontrolled and the report says so. Run `k >= 2` independent trials per cell when stochastic variance could flip the verdict (report spread or `pass^k`, and call gaps inside noise inconclusive). Route each subagent per the Subagents section; an agent that only dispatches, polls, or packs results takes `pstack-fast` when that optional profile exists.
5. **Grade deterministically first, then spawn one blinded judge**, per the **arena** skill's Phase C (skip the judge when deterministic checks decide the outcome). The judge is a fresh independent subagent, on `pstack-deep` when available, otherwise `subagent_explore`, never the parent's own read. Judge sees outputs by sanitized label and the subjective rubric only. Never a profile or model name.
6. **Verify manipulation adherence and zero contamination, not self-report.** Where a candidate subagent's session transcript is retrievable, confirm treatment opened the variant and control never read sibling variants, git history, or other runs. Devin transcripts are ATIF JSON files under the Devin config directory (`%APPDATA%\devin\cli\transcripts` on Windows, the platform equivalents elsewhere); use session metadata to keep only sessions whose working directory is this workspace, and never scan unrelated private transcripts. When a candidate's transcript is not retrievable, mark adherence verification degraded for that cell and fall back to the artifacts: which files exist in the candidate's dir, what the output shape implies it read. Grade chain-following from the files really read plus output shape, never self-report. When dropouts or non-adherence occur, report intention-to-treat totals over all assigned runs before any per-protocol slice.
7. **Read every candidate output yourself** end to end. Compare to the judge's verdict. Disagreement means a model is biased or the rubric is ambiguous. When output quality is human-read prose or judgment, include blinded baseline-vs-variant pairs so the operator can judge quality directly. Synthesize.

**Reply:** variant under test, checks and rubric, per-candidate notes, judge's verdict (if run), blinded pairs (when prose or judgment matters), your synthesis, and a recommendation for whether to promote, trim, or reject the variant.
