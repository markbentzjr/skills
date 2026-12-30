# Reflect

Capture durable learnings from the current session. Reflection is routing, not transcription.

## Process

1. Read `brain/index.md` and skim notes that overlap this session's topic.
2. Scan the conversation for:
   - user corrections and repeated preferences
   - mistakes, wrong assumptions, and their root causes
   - project architecture, commands, gotchas, and integration quirks learned
   - decisions made and why
   - friction in skills, tooling, delegation, or verification
   - repeated manual steps that should become scripts, tests, or checks
3. Skip trivia, transient task state, secrets, and anything already captured.
4. Route each learning:
   - durable project knowledge: `brain/codebase/` or another suitable brain section
   - durable user preference: `brain/preferences/`
   - reusable engineering judgment: `brain/principles/`
   - skill behavior: edit the relevant skill directly
   - enforceable rule: add or propose a script, lint rule, test, schema, or runtime check
   - unfinished work: todo or issue
5. Update indexes for files added or removed.

## Quality bar

Capture patterns, not incidents. A single correction can still qualify when the cost of repeating it is high. Quote the user's correction briefly when it carries precise intent.

## Output

```markdown
## Reflect summary
- Brain: [files created/updated, one line each]
- Skills: [skill files modified]
- Structural: [rules/scripts/checks added or proposed]
- Todos: [follow-up items]
```
