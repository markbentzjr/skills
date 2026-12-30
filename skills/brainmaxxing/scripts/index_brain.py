#!/usr/bin/env python3
"""Rebuild brain/index.md from markdown files in the vault.

The root index is rewritten; nested index files remain linked as section entrypoints.
Usage: index_brain.py [brain-dir]
"""

import sys
from pathlib import Path


def title_case_section(name: str) -> str:
    return name[:1].upper() + name[1:]


def main() -> int:
    brain = Path(sys.argv[1] if len(sys.argv) > 1 else "brain")
    if not brain.is_dir():
        return 0

    index = brain / "index.md"
    if not index.exists():
        return 0

    disk = sorted(
        p.relative_to(brain).with_suffix("").as_posix()
        for p in brain.rglob("*.md")
        if p.is_file() and p != index
    )

    existing_links = sorted(
        part.split("]]", 1)[0]
        for line in index.read_text(encoding="utf-8").splitlines()
        for part in line.split("[[")[1:]
    )
    if existing_links == disk:
        print(str(index))
        return 0

    sections = sorted({path.split("/", 1)[0] for path in disk if "/" in path})
    lines = ["# Brain"]

    grouped = set()
    for section in sections:
        entrypoint = section if section in disk else None
        files = [path for path in disk if path.startswith(section + "/")]
        if entrypoint:
            files.insert(0, entrypoint)
        if not files:
            continue
        grouped.update(files)
        lines.extend(["", f"## {title_case_section(section)}"])
        lines.extend(f"- [[{path}]]" for path in files)

    standalone = [path for path in disk if "/" not in path and path not in grouped]
    if standalone:
        lines.extend(["", "## Other"])
        lines.extend(f"- [[{path}]]" for path in standalone)

    index.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print(str(index))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
