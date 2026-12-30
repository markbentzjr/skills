#!/usr/bin/env python3
"""Concatenate markdown files into one snapshot with path headers.

Usage: snapshot_markdown.py <directory> <output-file>
"""

import sys
from pathlib import Path


def main() -> int:
    if len(sys.argv) != 3:
        print("Usage: snapshot_markdown.py <directory> <output-file>", file=sys.stderr)
        return 2

    root = Path(sys.argv[1])
    output = Path(sys.argv[2])
    if not root.is_dir():
        print(f"Not a directory: {root}", file=sys.stderr)
        return 2

    files = sorted(
        p for p in root.rglob("*.md")
        if p.is_file() and "node_modules" not in p.parts and not any(part == ".git" for part in p.parts)
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8", newline="\n") as out:
        for path in files:
            try:
                text = path.read_text(encoding="utf-8")
            except UnicodeDecodeError:
                text = path.read_text(encoding="utf-8", errors="replace")
            out.write(f"=== {path.as_posix()} ===\n")
            out.write(text)
            if not text.endswith("\n"):
                out.write("\n")
            out.write("\n")

    print(str(output))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
