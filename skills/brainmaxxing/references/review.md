# Review

Perform a principle-grounded review of code changes, a diff, a plan, or a PR. Do not modify the reviewed work.

## Steps

1. Read `brain/principles.md` and every linked principle relevant to the review. Always read fresh files.
2. Determine scope from the user's target, current diff, referenced plan, or branch. Ask only if there is nothing usable to infer.
3. Gather context:
   - small changes: read files directly
   - large changes: use parallel `subagent_explore` agents for dependencies, callers, tests, and architecture
4. Check whether the work claims to implement a plan phase. If so, compare actual changed files and behavior against that phase's scope.
5. Assess in order:
   - scope discipline
   - architecture and boundaries
   - code quality, duplication, error handling, and edge cases
   - tests and verification strength
   - performance and resource use
   - compliance with brain principles
6. Report all material issues together. Do not dribble them out one at a time.

## Issue format

Number each issue. Include:

- concrete file and line reference where possible
- severity: high, medium, or low
- why it matters, mapped to a principle when applicable
- two or three lettered options, including doing nothing when reasonable
- effort, risk, and maintenance impact for each option
- recommended option first

Severity guide:

- high: incorrect behavior, missing tests for new behavior, core scope violation, or architectural principle violation
- medium: worth fixing; several mediums may block acceptance
- low: style, docs, or minor improvement

## Verdict

End with one verdict:

- Accept: checks pass, scope clean, tests present and convincing
- Accept with notes: only low-severity optional issues
- Revise: high-severity issues or clustered mediums; include exact actionable feedback
