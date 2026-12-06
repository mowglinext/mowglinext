#!/usr/bin/env python3
"""Move stale repository-root build/install/log paths into the ros2 workspace."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path


EXCLUDED_DIRS = {".git", "build", "install", "installAfac", "log"}


def iter_text_files(root: Path):
    for directory, dirnames, filenames in os.walk(root, followlinks=False):
        current = Path(directory)
        dirnames[:] = [
            name
            for name in dirnames
            if name not in EXCLUDED_DIRS and not (current / name).is_symlink()
        ]
        if current == root / ".vscode":
            dirnames[:] = [name for name in dirnames if name != "ros_logs"]
        for filename in filenames:
            path = current / filename
            if path.is_symlink():
                continue
            yield path


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Replace absolute <repo>/build/, <repo>/install/, and <repo>/log/ "
            "references with paths under <repo>/ros2/."
        )
    )
    parser.add_argument(
        "--repo",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Repository root (defaults to this script's repository).",
    )
    parser.add_argument(
        "--apply",
        action="store_true",
        help="Write changes. Without this option, only show the preview.",
    )
    args = parser.parse_args()

    root = args.repo.expanduser().resolve()
    if not root.is_dir():
        parser.error(f"repository root is not a directory: {root}")

    replacements = {}
    for directory in ("build", "install", "log"):
        replacements[(root / directory).as_posix() + "/"] = (
            (root / "ros2" / directory).as_posix() + "/"
        )
        replacements[f"${{workspaceFolder}}/{directory}/"] = (
            f"${{workspaceFolder}}/ros2/{directory}/"
        )
    changed_files = 0
    replacement_count = 0
    errors = 0

    for path in iter_text_files(root):
        try:
            content = path.read_bytes()
            text = content.decode("utf-8")
        except UnicodeDecodeError:
            continue
        except OSError as exc:
            print(f"ERROR {path}: {exc}", file=sys.stderr)
            errors += 1
            continue

        count = sum(text.count(old_prefix) for old_prefix in replacements)
        if not count:
            continue

        updated = text
        for old_prefix, new_prefix in replacements.items():
            updated = updated.replace(old_prefix, new_prefix)
        relative_path = path.relative_to(root)
        action = "UPDATE" if args.apply else "WOULD UPDATE"
        print(f"{action} {relative_path}: {count} replacement(s)")
        changed_files += 1
        replacement_count += count

        if args.apply:
            try:
                path.write_text(updated, encoding="utf-8", newline="")
            except OSError as exc:
                print(f"ERROR {path}: {exc}", file=sys.stderr)
                errors += 1

    verb = "Applied" if args.apply else "Preview:"
    print(f"{verb} {replacement_count} replacement(s) in {changed_files} file(s).")
    if errors:
        print(f"Encountered {errors} error(s).", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
