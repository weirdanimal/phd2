# Backlog: phd2

Tracker: docs/agents/issue-tracker.md
Workflow: 21
Lands: local

## Destination

Clouds can no longer walk the mount off target: guiding refuses runaway net motion, keeps a known guide star across restarts, and can guide on the star pattern as a whole, each an opt-in setting that can be switched back to stock behaviour.

## Notes

- Releases are tested one at a time on Mark's rigs (Windows installers built by CI) before the next one starts.
- `develop` is the fork's own development merge branch (local only; `master` mirrors upstream PHD2). Feature branches start from it and merge back into it; `autofind-eccentricity` and `motion-limit` are kept as they were merged, for eventual pull requests to upstream PHD2 (each will be rebuilt on upstream `master` without the backlog files and the Windows build workflow). Nothing is pushed without Mark's word.
- Linux build in the sandbox: out of tree in `~/phd2-work/build`, `-DOPENSOURCE_ONLY=1` (vendor SDKs clash at link time on Linux).
- Specs and plans for items started before this backlog live outside the repository in `~/phd2-work/specs/` and `~/phd2-work/plans/`.
- Evidence for the cloud failure mode: the C11 guide log of 2026-12-11 (three walk-offs, 21:36, 00:46, 01:52) and the matching NINA log.
- Reviews: Astra (opencode `review-xhigh`) plus an Opus reviewer on plans and whole branches; every finding is verified before it is acted on.

## Themes

1. [Cloud walk-off](themes/cloud-walk-off.md): stop guiding on noise from driving the mount away when clouds arrive, especially right after a guiding restart

## Ranked

1. [Guiding motion limit](issues/01-guiding-motion-limit.md)
2. [Keep the previous guide star on a guiding restart](issues/02-keep-guide-star-on-restart.md)
3. [Constellation guiding as a selectable mode](issues/03-constellation-guiding.md)
4. [Move back after a motion-limit trip](issues/04-move-back-after-trip.md)

## Out of scope

- AO (step guider) support for the motion limit: no AO on either rig; the limit stays inactive with an AO configured.

## Caps

- steps: 6
- files: 8
- integration steps count double: a step whose test starts the PHD2 application or drives it over the event server
- readiness proxy: 5 acceptance criteria, 3 seams
- executor budget: half the executor's context window
- explorer budget: 150k tokens
- run budget: 1
- plan: 600 lines, code blocks 40 lines
- last retro: never

## Review

| Size | Up to | Plan review | Code review |
|---|---|---|---|
| small | 2 steps and 3 files | none | two-axis |
| medium | 4 steps and 6 files | two-axis | two-axis |
| large | anything over, and every security surface | independent | two-axis and independent |

- independent: Astra (GPT via the opencode MCP, agent `review-xhigh`) beside an Opus reviewer, both read-only by their task prompts
- security surfaces: none beyond the workflow's list
- review snapshots: none
