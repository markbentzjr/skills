# Brain

Read and write durable project memory in `brain/`.

## Before writing

Read `brain/index.md`, then the relevant entrypoint:

- `brain/principles.md` for engineering judgment and design principles
- `brain/plans/index.md` for active or historical implementation plans
- nearby notes in the target directory for project-specific knowledge

## Structure

```text
brain/
  index.md              root entrypoint, links only
  principles.md         principle entrypoint, links only
  principles/           reusable engineering judgment
  codebase/             project-specific knowledge and gotchas
  preferences/          durable user or workflow preferences
  plans/                implementation plans
```

Directories are examples, not mandatory. When adding a new top-level category, give it an index file containing links only.

## Write conventions

- One topic per file; use lowercase hyphenated filenames.
- Use plain markdown with one `# Title`; no YAML frontmatter in brain notes.
- Bullets over prose. Keep notes under about 50 lines; split rather than growing a mega-file.
- Link notes with `[[section/file-name]]` wikilinks. Keep indexes link-only.
- Prefer updating or merging an existing note over creating a near-duplicate.
- Include evidence or source when the fact is non-obvious: file path, command, measured result, or user correction.
- Do not store secrets or transient task state.

## Durability test

Ask: "Would this materially help a future session or a different task?"

- Yes: write or update a brain note.
- Only this implementation plan: put it in the plan file.
- A recurring agent-process failure: update the relevant skill or encode a structural check.
- Follow-up work: record a todo or issue instead of pretending it is knowledge.

## After writing

Update `brain/index.md` and any relevant section index for files added, renamed, merged, or removed. You may run:

```bash
python <skill-dir>/scripts/index_brain.py brain
```

Then inspect the diff for accidental deletion or unrelated changes.
