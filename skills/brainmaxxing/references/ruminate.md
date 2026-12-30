# Ruminate

Mine past Devin CLI sessions for repeated corrections, preferences, and project knowledge that never reached the brain.

## Process

1. Read `brain/index.md` and build a snapshot:

   ```bash
   python <skill-dir>/scripts/snapshot_markdown.py brain <tmp>/brain-snapshot.md
   ```

2. Locate Devin transcripts. On this Windows installation they are usually:

   ```text
   %APPDATA%\devin\cli\transcripts\*.json
   ```

   The extraction script also checks common Linux and macOS locations.
3. Extract sessions into temporary text batches:

   ```bash
   python <skill-dir>/scripts/extract_devin_transcripts.py <tmp>/ruminate --batches 4
   ```

   The extractor defaults to sessions overlapping the current workspace. Use `--workspace <path>` for another project or `--all-workspaces` only when the user explicitly wants a cross-project mine. Use date filters such as `--from 2026-12-01` when the user asks for a bounded pass.
4. Analyze batches. For more than a few sessions, dispatch parallel `subagent_explore` agents, one per batch, each with fresh context. Ask each agent to identify:
   - direct user corrections, quoting the user's words
   - repeated preferences and workflow patterns
   - technical learnings, gotchas, and project facts
   - frustrations and wasted effort
   - requested capabilities or missing skills
5. Give agents the topics already captured in the brain so they do not resurface known knowledge.
6. Synthesize and deduplicate findings. Filter aggressively:
   - prefer patterns across multiple sessions over one-off incidents
   - always surface factual errors in current brain notes
   - keep high-impact one-offs when repeating them would be expensive
   - discard trivial or already-captured material
7. Present a table with finding, evidence/frequency, and proposed action. Apply only approved additions or cleanup.
8. Remove the temporary extraction directory after use.

## Output

Separate three buckets:

- `Already captured`: no action
- `Recommended`: durable, repeated, or high-impact findings
- `Rejected`: one-off, low-signal, or transient findings

When a finding concerns how a skill operates, update that skill rather than putting process instructions in the brain.
