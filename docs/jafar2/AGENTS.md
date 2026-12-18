# AGENTS.md: process card

A made-up shared repository worked in by a pair. Every agent session reads this card first.

- **Tier:** T2.
- **Lead:** Claude Code.
- **Allowed providers:** Claude Code and Gemini. Others only after a change to this card.
- **Exact head:** the commit SHA at the tip of the pull request. Each review and
  approval names it. A new push makes the review and approval stale, so both are done again.
- **Hardware runs:** commands that move the robot (wheels, pan-tilt, LED) run only while the
  person with the robot watches; agents ask first. New motion code passes in simulation first.

## Review route (V)

- Each provider reviews the other: Gemini reviews Claude Code's changes, and Claude Code reviews Gemini's.
- The reviewer is read-only. It checks out the exact head, does not push or edit,
  and records its findings and the SHA on the pull request.
- **Fallback (F + H):** if the other provider is unavailable, a fresh session of the
  author's provider (no shared context with the authoring session) reviews the exact
  head. Human approval (H) is still required, as always.

## Approval (H)

- Required on every pull request. The partner (the human who is not the author)
  approves the exact head before merge. The author never approves their own change.

## Integration

- The author merges their own pull request once V and H are both done on the exact head.

## Protection on main

- No direct pushes. Every change lands through a pull request.
- Merging needs one approving review by the partner and green checks.
- A new push dismisses earlier approvals.

## Deviations

- Small fixes need no issue. They still go through V, H and the rules above.
