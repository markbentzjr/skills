#!/usr/bin/env python3
"""Extract user and agent messages from Devin CLI transcript JSON files.

Usage:
  extract_devin_transcripts.py <output-dir> [transcript-dir] [options]

Devin transcripts use the ATIF schema: a top-level object with a `steps` list.
Each step has `source` (system/user/agent) and string `message` content.
"""

import argparse
import json
import os
import sys
from datetime import date, datetime
from pathlib import Path


def transcript_dir_candidates() -> list[Path]:
    home = Path.home()
    candidates = []
    appdata = os.environ.get("APPDATA")
    if appdata:
        candidates.append(Path(appdata) / "devin" / "cli" / "transcripts")
    candidates.extend([
        home / ".config" / "devin" / "cli" / "transcripts",
        home / ".local" / "share" / "devin" / "cli" / "transcripts",
        home / "Library" / "Application Support" / "devin" / "cli" / "transcripts",
    ])
    return candidates


def default_transcript_dir() -> Path | None:
    for candidate in transcript_dir_candidates():
        if candidate.is_dir():
            return candidate
    return None


def transcript_workspaces(data: dict) -> list[str]:
    """Read workspace paths from the system_info step, when present."""
    steps = data.get("steps") if isinstance(data, dict) else None
    if not isinstance(steps, list):
        return []

    marker = "Current workspace directories:"
    for step in steps:
        if not isinstance(step, dict) or step.get("source") != "system":
            continue
        message = step.get("message")
        if not isinstance(message, str) or marker not in message:
            continue
        lines = message.splitlines()
        try:
            start = next(i for i, line in enumerate(lines) if marker in line) + 1
        except StopIteration:
            return []
        workspaces = []
        for line in lines[start:]:
            stripped = line.strip()
            if not stripped or stripped.startswith("Platform:"):
                break
            if stripped.endswith(" (cwd)"):
                stripped = stripped[:-6]
            workspaces.append(stripped)
        return workspaces
    return []


def normalize_path(path: str) -> str:
    return os.path.normcase(os.path.abspath(os.path.expanduser(path)))


def path_contains(parent: str, child: str) -> bool:
    try:
        return os.path.commonpath([parent, child]) == parent
    except ValueError:
        return False


def workspace_matches(transcript_paths: list[str], workspace: str) -> bool:
    if not transcript_paths:
        return False
    wanted = normalize_path(workspace)
    for raw in transcript_paths:
        candidate = normalize_path(raw)
        if candidate == wanted or path_contains(candidate, wanted) or path_contains(wanted, candidate):
            return True
    return False


def file_mod_date(path: Path) -> date:
    return datetime.fromtimestamp(path.stat().st_mtime).date()


def clean_message(text: str) -> str:
    return text.replace("\r\n", "\n").strip()


def extract_messages(path: Path) -> list[str]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError, UnicodeDecodeError):
        return []

    steps = data.get("steps") if isinstance(data, dict) else None
    if not isinstance(steps, list):
        return []

    messages = []
    for step in steps:
        if not isinstance(step, dict):
            continue
        source = step.get("source")
        if source not in {"user", "agent"}:
            continue
        text = step.get("message")
        if not isinstance(text, str):
            continue
        text = clean_message(text)
        if len(text) <= 10:
            continue
        if text.startswith("<system-reminder>") and text.endswith("</system-reminder>"):
            continue
        if source == "user":
            messages.append(f"[USER]: {text[:3000]}")
        else:
            messages.append(f"[ASSISTANT]: {text[:800]}")
    return messages


def main() -> int:
    parser = argparse.ArgumentParser(description="Extract messages from Devin CLI transcript JSON files.")
    parser.add_argument("output_dir", help="Directory to write extracted conversations")
    parser.add_argument("transcript_dir", nargs="?", help="Directory containing Devin transcript .json files")
    parser.add_argument("--batches", type=int, default=5, help="Number of batch manifests (default: 5)")
    parser.add_argument("--from", dest="from_date", type=date.fromisoformat,
                        help="Include transcripts modified on or after this date (YYYY-MM-DD)")
    parser.add_argument("--to", dest="to_date", type=date.fromisoformat,
                        help="Include transcripts modified on or before this date (YYYY-MM-DD)")
    parser.add_argument("--min-size", type=int, default=500,
                        help="Minimum transcript size in bytes (default: 500)")
    parser.add_argument("--workspace", default=str(Path.cwd()),
                        help="Only include sessions overlapping this workspace (default: current directory)")
    parser.add_argument("--all-workspaces", action="store_true",
                        help="Include sessions from every workspace")
    args = parser.parse_args()

    transcript_dir = Path(args.transcript_dir) if args.transcript_dir else default_transcript_dir()
    if transcript_dir is None or not transcript_dir.is_dir():
        print("Could not find a Devin transcript directory; pass it explicitly.", file=sys.stderr)
        return 2

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    files = []
    workspace_skipped = 0
    for path in transcript_dir.glob("*.json"):
        try:
            size = path.stat().st_size
            modified = file_mod_date(path)
        except OSError:
            continue
        if size < args.min_size:
            continue
        if args.from_date and modified < args.from_date:
            continue
        if args.to_date and modified > args.to_date:
            continue
        if not args.all_workspaces:
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError, UnicodeDecodeError):
                data = {}
            if not workspace_matches(transcript_workspaces(data), args.workspace):
                workspace_skipped += 1
                continue
        files.append(path)

    files.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    scope = "all workspaces" if args.all_workspaces else f"workspace {args.workspace}"
    print(f"Found {len(files)} transcripts in {transcript_dir} for {scope}", file=sys.stderr)
    if workspace_skipped:
        print(f"Skipped {workspace_skipped} transcripts outside the workspace", file=sys.stderr)

    extracted = []
    for index, path in enumerate(files):
        messages = extract_messages(path)
        if not messages:
            continue
        out_path = output_dir / f"{index:03d}_{path.stem}.txt"
        out_path.write_text("\n\n".join(messages) + "\n", encoding="utf-8", newline="\n")
        extracted.append(out_path)

    print(f"Extracted {len(extracted)} transcripts with user/agent content", file=sys.stderr)

    batch_dir = output_dir / "batches"
    batch_dir.mkdir(parents=True, exist_ok=True)
    batches = max(1, args.batches)
    batch_size = max(1, (len(extracted) + batches - 1) // batches)
    for batch_number in range(batches):
        batch_files = extracted[batch_number * batch_size:(batch_number + 1) * batch_size]
        if not batch_files:
            continue
        manifest = batch_dir / f"batch_{batch_number}.txt"
        manifest.write_text("\n".join(str(p) for p in batch_files) + "\n", encoding="utf-8", newline="\n")
        print(f"Batch {batch_number}: {len(batch_files)} transcripts", file=sys.stderr)

    print(str(output_dir))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
