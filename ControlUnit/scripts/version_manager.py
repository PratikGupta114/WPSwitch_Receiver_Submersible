#!/usr/bin/env python3
"""
version_manager.py — Per-variant firmware version manager for WPSwitch Submersible ControlUnit.

Reads and writes firmware_versions.json to track independent version numbers
for each board variant (prototype, rev1, revN, …).

Usage:
    python3 scripts/version_manager.py get <variant>
    python3 scripts/version_manager.py increment <variant> [--description "..."]
    python3 scripts/version_manager.py increment <variant> --minor [--description "..."]
    python3 scripts/version_manager.py increment <variant> --major [--description "..."]
    python3 scripts/version_manager.py set <variant> <version> [--description "..."]

Exit codes:
    0  Success (version printed to stdout)
    1  Usage / argument error
    2  Invalid version format
    3  JSON read/write error
"""

import json
import os
import re
import sys
from datetime import datetime, timezone

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
VERSIONS_FILE = os.path.join(PROJECT_ROOT, "firmware_versions.json")

VERSION_PATTERN = re.compile(r"^(\d+)\.(\d+)\.(\d+)$")

DEFAULT_INITIAL_VERSION = "0.0.1"
DEFAULT_INITIAL_DESCRIPTION = "Initial version"


def _load_versions():
    """Load firmware_versions.json, returning the parsed dict."""
    if not os.path.isfile(VERSIONS_FILE):
        return {"variants": {}}
    try:
        with open(VERSIONS_FILE, "r") as f:
            return json.load(f)
    except (json.JSONDecodeError, OSError) as exc:
        print(f"Error reading {VERSIONS_FILE}: {exc}", file=sys.stderr)
        sys.exit(3)


def _save_versions(data):
    """Write firmware_versions.json with pretty formatting."""
    try:
        with open(VERSIONS_FILE, "w") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
            f.write("\n")
    except OSError as exc:
        print(f"Error writing {VERSIONS_FILE}: {exc}", file=sys.stderr)
        sys.exit(3)


def _validate_version(version_str):
    """Validate that version_str matches x.y.z format. Returns (major, minor, patch) or exits."""
    m = VERSION_PATTERN.match(version_str)
    if not m:
        print(
            f"Invalid version format: '{version_str}'. Expected x.y.z (e.g. 1.2.3)",
            file=sys.stderr,
        )
        sys.exit(2)
    return int(m.group(1)), int(m.group(2)), int(m.group(3))


def _now_iso():
    """Return current local time as ISO 8601 string with timezone offset."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _ensure_variant(data, variant):
    """Ensure the variant entry exists, creating it with defaults if missing."""
    if variant not in data["variants"]:
        data["variants"][variant] = {
            "current_version": DEFAULT_INITIAL_VERSION,
            "version_history": [
                {
                    "version": DEFAULT_INITIAL_VERSION,
                    "timestamp": _now_iso(),
                    "description": DEFAULT_INITIAL_DESCRIPTION,
                }
            ],
        }
        _save_versions(data)


def _record_version_change(data, variant, new_version, description):
    """Update current_version and append to version_history."""
    entry = data["variants"][variant]
    entry["current_version"] = new_version
    entry["version_history"].append(
        {
            "version": new_version,
            "timestamp": _now_iso(),
            "description": description,
        }
    )
    _save_versions(data)


# ── Commands ─────────────────────────────────────────────────────────────────


def cmd_get(variant):
    """Print the current version for a variant."""
    data = _load_versions()
    _ensure_variant(data, variant)
    print(data["variants"][variant]["current_version"])


def cmd_set(variant, version_str, description):
    """Set an explicit version for a variant."""
    _validate_version(version_str)
    data = _load_versions()
    _ensure_variant(data, variant)

    if not description:
        description = f"Version manually set to {version_str}"

    _record_version_change(data, variant, version_str, description)
    print(version_str)


def cmd_increment(variant, bump_type, description):
    """Increment the version for a variant (patch, minor, or major)."""
    data = _load_versions()
    _ensure_variant(data, variant)

    current = data["variants"][variant]["current_version"]
    major, minor, patch = _validate_version(current)

    if bump_type == "major":
        major += 1
        minor = 0
        patch = 0
    elif bump_type == "minor":
        major = major
        minor += 1
        patch = 0
    else:  # patch (default)
        patch += 1

    new_version = f"{major}.{minor}.{patch}"

    if not description:
        description = f"{bump_type.capitalize()} version increment ({current} -> {new_version})"

    _record_version_change(data, variant, new_version, description)
    print(new_version)


# ── CLI Entry Point ──────────────────────────────────────────────────────────


def _print_usage():
    print(
        "Usage:\n"
        "  version_manager.py get <variant>\n"
        "  version_manager.py increment <variant> [--minor|--major] [--description \"...\"]\n"
        "  version_manager.py set <variant> <version> [--description \"...\"]\n",
        file=sys.stderr,
    )


def _extract_description(args):
    """Extract --description value from args list, returning (remaining_args, description)."""
    description = ""
    remaining = []
    i = 0
    while i < len(args):
        if args[i] == "--description" and i + 1 < len(args):
            description = args[i + 1]
            i += 2
        else:
            remaining.append(args[i])
            i += 1
    return remaining, description


def main():
    if len(sys.argv) < 3:
        _print_usage()
        sys.exit(1)

    command = sys.argv[1]
    variant = sys.argv[2]
    extra_args = sys.argv[3:]

    if command == "get":
        cmd_get(variant)

    elif command == "set":
        extra_args, description = _extract_description(extra_args)
        if len(extra_args) < 1:
            print("Error: 'set' requires a version argument.", file=sys.stderr)
            _print_usage()
            sys.exit(1)
        cmd_set(variant, extra_args[0], description)

    elif command == "increment":
        extra_args, description = _extract_description(extra_args)
        bump_type = "patch"  # default
        for arg in extra_args:
            if arg in ("--minor", "-m"):
                bump_type = "minor"
            elif arg in ("--major", "-M"):
                bump_type = "major"
            else:
                print(f"Unknown increment option: {arg}", file=sys.stderr)
                _print_usage()
                sys.exit(1)
        cmd_increment(variant, bump_type, description)

    else:
        print(f"Unknown command: {command}", file=sys.stderr)
        _print_usage()
        sys.exit(1)


if __name__ == "__main__":
    main()
