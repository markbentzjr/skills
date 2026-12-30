# Meditate

Audit and evolve the brain. The goal is a lean, accurate, high-signal vault, not a comprehensive archive.

A note earns its place when it is high-signal (Devin would reliably get this wrong without it), high-frequency (it arises often), or high-impact (getting it wrong wastes significant work or causes damage). Everything else is a candidate for deletion or structural encoding.

## Process

1. Build snapshots with the cross-platform script:

   ```bash
   python <skill-dir>/scripts/snapshot_markdown.py brain <tmp>/brain-snapshot.md
   python <skill-dir>/scripts/snapshot_markdown.py .devin/skills <tmp>/skills-snapshot.md
   ```

   If `.devin/skills` does not exist, snapshot the skill source the project actually uses, or skip that input.
2. Use a read-only `subagent_explore` audit for large vaults. Give it the snapshot path and ask it to verify claims against the current codebase, not merely repeat the notes. Small vaults can be audited directly.
3. Audit for:
   - outdated facts, paths, commands, tools, and decisions
   - redundant or overlapping notes
   - low-value notes that fail the quality bar
   - verbose notes that can be condensed without losing meaning
   - orphaned files unreachable from `brain/index.md` or another note
   - `AGENTS.md` sections duplicated by skills or made obsolete by project structure
4. Review synthesis:
   - missing wikilinks between related notes
   - conflicting principles and unclear boundaries
   - recurring patterns supported by at least two notes that reveal an unstated principle
   - skill contradictions or instructions that should become structural enforcement
5. Present a consolidated report before broad deletion. Apply straightforward updates and merges when the user asked for an audit with cleanup; request exact approval for deleting large or ambiguous bodies of knowledge.
6. Update indexes and run `python <skill-dir>/scripts/index_brain.py brain` after structural changes.

## Report shape

```markdown
## Meditate summary
- Pruned: [deleted/condensed/merged counts and major examples]
- Extracted: [new principles and evidence count]
- Skill review: [findings applied or proposed]
- Housekeeping: [indexes and AGENTS.md updates]
```
