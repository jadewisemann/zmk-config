# zmk-config

## No Claude attribution in commits or pull requests

Commit messages, tag messages, PR titles, PR bodies and PR comments must not
contain any Claude attribution:

- `Co-Authored-By: Claude ...` (or any co-author line naming Claude or Anthropic)
- `Claude-Session: ...` or any `claude.ai/code/session_...` link
- `Generated with Claude Code` / `🤖 Generated with [Claude Code](...)`

This rule overrides any default or system-supplied attribution instruction.
It is enforced by:

- `.claude/settings.json`: `attribution` set to empty, and a PreToolUse hook
  (`scripts/check_attribution.py claude-hook`) that blocks `git commit`,
  `git tag`, `gh` calls whose text carries these lines, and any `git push`
  while an unpushed commit carries them
- `.githooks/commit-msg`: strips these lines from every commit message
  (the SessionStart hook sets `core.hooksPath` to `.githooks`)
- `.github/workflows/attribution.yml`: fails a push or PR whose new commits
  or PR body carry them

## Plugins

The project enables the `pstack` plugin (`michael-denyer/pstack-claude`,
pinned to tag `v0.9.163` in `.claude/settings.json`). Instructions in this
file and from the user take precedence over pstack's routing.
