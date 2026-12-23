# Skill Behavior Evals

`skill-evals/raptor-protocol.json` is a manually run behavior-evaluation set.
It covers review-only termination, decision-dependent authority gates,
retaining partial answers, concise stage reports, and separating jokes from
findings.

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
