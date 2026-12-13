# Guiding motion limit

Kind: build
Status: claimed
Theme: cloud-walk-off
Blocked by: none

## Why

Guiding on cloud noise sent pulse trains that walked the C11 up to 14′ off target. An opt-in cap on net commanded motion in a rolling window stops the walk at the first pulse pair that would exceed it, and holds guiding so NINA's Restore Guiding can restart it.

## Brief

Started before this backlog existed. The approved design (revision 4) is `~/phd2-work/specs/2026-12-13-guiding-motion-limit-design.md`; the implementation plan (revision 3, reviewed twice by Astra and once by Opus) is `~/phd2-work/plans/2026-12-13-guiding-motion-limit.md`. Built on branch `motion-limit` from `autofind-eccentricity`, task by task with a fresh implementer and reviewer per task.

**Acceptance criteria**

- [ ] Unit tests (motion record, endpoint check, pulse preview, limiter, settle gate) pass in `MotionLimitTests`.
- [ ] Replay of the 2026-12-11 C11 guide log trips in each of the three cloud walk-offs and nowhere in clear sky.
- [ ] Simulator smoke cases from the design pass, including exactly one SettleDone per settle and AO bumps unchanged.
- [ ] With the setting off, PHD2 sends what it sends today.
- [ ] Mark: PHD2 Log Viewer reads a log with a trip; NINA Restore Guiding restarts guiding after a trip; one real C11 night.
