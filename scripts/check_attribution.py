#!/usr/bin/env python3
"""Keep Claude attribution lines out of commits and pull requests.

Modes:
  strip FILE      commit-msg hook: remove attribution lines from FILE
  range REV...    exit 1 if any commit in `git log REV...` carries one
  text            exit 1 if stdin carries one
  claude-hook     Claude Code PreToolUse hook for Bash (JSON on stdin);
                  blocks commits, tags, gh calls and pushes that carry one
"""
import json
import re
import subprocess
import sys

PATTERNS = [
    r"co-authored-by:.*(claude|anthropic)",
    r"claude-session:",
    r"generated with \[?claude code",
    r"claude\.ai/code/session_",
]
LINE = re.compile("|".join(PATTERNS), re.IGNORECASE)
WRITES_TEXT = re.compile(r"\bgit\b.*\b(commit|commit-tree|tag|notes|merge)\b|\bgh\b")
PUSH = re.compile(r"\bgit\b.*\bpush\b")


def offending(text):
    return [line for line in text.splitlines() if LINE.search(line)]


def strip(path):
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    kept = [line for line in lines if not LINE.search(line)]
    while kept and kept[-1].strip() == "":
        kept.pop()
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(kept) + "\n")
    return 0


def commits(revs):
    out = subprocess.run(
        ["git", "log", "--format=%H%x00%B%x01", *revs],
        capture_output=True, text=True, check=True,
    ).stdout
    found = []
    for entry in out.split("\x01"):
        if "\x00" not in entry:
            continue
        sha, body = entry.strip("\n").split("\x00", 1)
        bad = offending(body)
        if bad:
            found.append((sha[:10], bad))
    return found


def report(found, where):
    for sha, bad in found:
        for line in bad:
            print(f"{where} {sha}: {line.strip()}", file=sys.stderr)


def claude_hook():
    data = json.load(sys.stdin)
    cmd = (data.get("tool_input") or {}).get("command", "")
    reasons = []
    if WRITES_TEXT.search(cmd) and offending(cmd):
        reasons.append("the command text carries a Claude attribution line")
    if PUSH.search(cmd):
        try:
            found = commits(["HEAD", "--not", "--remotes"])
        except subprocess.CalledProcessError:
            found = []
        if found:
            report(found, "unpushed commit")
            reasons.append("unpushed commits carry Claude attribution lines; "
                           "reword them before pushing")
    if not reasons:
        return 0
    print("Blocked by this repository's rule: commit messages and PR text must "
          "not contain Co-Authored-By: Claude, Claude-Session links or "
          "'Generated with Claude Code' (see CLAUDE.md). " + "; ".join(reasons),
          file=sys.stderr)
    return 2


def main(argv):
    if len(argv) >= 2 and argv[0] == "strip":
        return strip(argv[1])
    if len(argv) >= 2 and argv[0] == "range":
        found = commits(argv[1:])
        report(found, "commit")
        return 1 if found else 0
    if argv == ["text"]:
        bad = offending(sys.stdin.read())
        for line in bad:
            print(line.strip(), file=sys.stderr)
        return 1 if bad else 0
    if argv == ["claude-hook"]:
        return claude_hook()
    print(__doc__, file=sys.stderr)
    return 64


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
