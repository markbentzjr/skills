#!/usr/bin/env python3
"""Install or repair a project brain vault without overwriting existing notes.

Usage: bootstrap_brain.py [project-root]
The script locates templates relative to its own skill directory.
"""

import shutil
import subprocess
import sys
from pathlib import Path

HEADING = "## Brain memory"
BLOCK = """## Brain memory

The `brain/` directory is persistent project memory. Before non-trivial work, read `brain/index.md` and any linked notes relevant to the task. After mistakes, corrections, or durable project learnings, update the brain or invoke the `brainmaxxing` skill. Keep secrets and transient task state out of the vault.
"""


def copy_missing(template: Path, target: Path) -> tuple[list[Path], list[Path]]:
    added = []
    kept = []
    for source in sorted(template.rglob("*")):
        if not source.is_file():
            continue
        relative = source.relative_to(template)
        destination = target / relative
        if destination.exists():
            kept.append(destination)
            continue
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
        added.append(destination)
    return added, kept


def upsert_agents_block(project: Path) -> str:
    agents = project / "AGENTS.md"
    if not agents.exists():
        agents.write_text(BLOCK, encoding="utf-8", newline="\n")
        return "created"

    text = agents.read_text(encoding="utf-8")
    lines = text.splitlines()
    start = next((i for i, line in enumerate(lines) if line.strip() == HEADING), None)
    if start is None:
        separator = "" if text.endswith("\n") else "\n"
        addition = separator
        if text.strip():
            addition += "\n"
        agents.write_text(text + addition + BLOCK, encoding="utf-8", newline="\n")
        return "appended"

    end = len(lines)
    for i in range(start + 1, len(lines)):
        if lines[i].startswith("## "):
            end = i
            break

    block_lines = BLOCK.rstrip("\n").splitlines()
    if end < len(lines):
        block_lines.append("")
    new_lines = lines[:start] + block_lines + lines[end:]
    new_text = "\n".join(new_lines) + "\n"
    if new_text == text:
        return "unchanged"
    agents.write_text(new_text, encoding="utf-8", newline="\n")
    return "updated"


def main() -> int:
    project = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
    skill_dir = Path(__file__).resolve().parents[1]
    template = skill_dir / "templates" / "brain"
    brain = project / "brain"

    if not template.is_dir():
        print(f"Missing template vault: {template}", file=sys.stderr)
        return 2

    added, kept = copy_missing(template, brain)
    agents_status = upsert_agents_block(project)

    indexer = skill_dir / "scripts" / "index_brain.py"
    subprocess.run([sys.executable, str(indexer), str(brain)], check=True, stdout=subprocess.DEVNULL)

    print(f"brain_files_added={len(added)}")
    print(f"brain_files_kept={len(kept)}")
    print(f"agents_md={agents_status}")
    print(f"project={project}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
