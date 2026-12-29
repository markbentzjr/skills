# Skill Behavior Evals

`skill-evals/raptor-protocol.json` is a manually run behavior-evaluation set.
It covers review-only termination, decision-dependent authority gates,
retaining partial answers, concise stage reports, mixed cleanup and website
requests, and distinguishing local drafts from published skills.

For each run:

1. Start a fresh agent session with the current skill installed and no prior
   conversation context.
2. Give the agent the case prompt without showing its `must` or `must_not`
   criteria.
3. Score the response against every criterion.
4. Save the model, skill revision, response, and criterion-by-criterion result.

The pytest check validates the eval corpus and required skill instructions. It
does not grade model behavior. Run the cases against a real agent when changing
the skill.

## Comparing Raptor releases

Run `git rev-parse HEAD:skills/raptor-protocol HEAD:tests/skill-evals/raptor-protocol.json HEAD:tests/test_raptor_skill_eval.py`
in both checkouts. The three IDs should match in order, even when the commits
differ. The first ID covers the whole skill, including linked examples.
After publication, fetch and compare the requested remote branches instead
of `HEAD`. This does not verify the installed plugin.
