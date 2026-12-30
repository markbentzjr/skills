# Bootstrap

Install or repair the project-local brain vault without overwriting existing memory.

## Steps

1. Confirm the project root. Use the current workspace root unless the user named another directory.
2. Run the bootstrap script from the target project root:

   ```bash
   python <skill-dir>/scripts/bootstrap_brain.py .
   ```

   The script:
   - copies missing starter files from `<skill-dir>/templates/brain/` into `brain/`
   - never overwrites existing notes
   - creates or updates this block in `AGENTS.md`:

     ```markdown
     ## Brain memory

     The `brain/` directory is persistent project memory. Before non-trivial work, read `brain/index.md` and any linked notes relevant to the task. After mistakes, corrections, or durable project learnings, update the brain or invoke the `brainmaxxing` skill. Keep secrets and transient task state out of the vault.
     ```

   - rebuilds `brain/index.md`
3. Verify the result:
   - `brain/index.md` links the starter principles and plans index
   - `AGENTS.md` contains the brain block exactly once
   - the script's `brain_files_kept` count accounts for pre-existing files
   - no unrelated `AGENTS.md` content changed
4. If the project already has a custom brain introduction in `AGENTS.md`, compare it with the generated block and keep the clearer version. Do not duplicate both.

## Completion

Report whether the vault was created, repaired, or already present. List how many starter files were added, how many existing files were kept, and whether `AGENTS.md` was created, appended, updated, or unchanged.
