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

- [x] Unit tests (motion record, endpoint check, pulse preview, limiter, settle gate) pass in `MotionLimitTests`.
- [x] Replay of the 2026-12-11 C11 guide log trips in each of the three cloud walk-offs and nowhere in clear sky.
- [x] Simulator smoke cases from the design pass, including exactly one SettleDone per settle and AO bumps unchanged.
- [x] With the setting off, PHD2 sends what it sends today.
- [ ] Mark: PHD2 Log Viewer reads a log with a trip; NINA Restore Guiding restarts guiding after a trip; one real C11 night.

## Notes

- 2026-12-13: built on `motion-limit` (16 signed commits), merged with `autofind-eccentricity` into `develop` from `master`; both source branches kept. 79 unit tests; whole tree 5/5; 0 warnings (Linux).
- Replay: C11 trips at 21:35:58, 00:46:20, 00:54:36 (inside the 00:46 cloud episode) and 01:52:14; 103APO once at 00:39:48; clear-sky peaks 8.9″ (C11) and 15.7″ (103APO).
- Whole-branch review by Astra and Opus; one fix wave and one residual round; Astra's final re-review approves.
- Waiting on Mark: Windows build, NINA Restore Guiding at a 10″ limit, Log Viewer, one C11 night.
- Scratch `.temp/phd2/item01/build-workspace/` holds the simulator harness (`sim/`, scenario scripts `t8/`) and the log replay (`replay/`), needed for the acceptance checks; `final-fix-report.md` there lists the reviewers' evidence.
- Known, deferred: an INDI disconnect while held can let one queued exposure shift the lock before the clock is rebased; a forced recalibration while a move is outstanding can delay the hold-ended line until the next guiding start. Neither occurs on the C11 (ASCOM, no forced recalibration).
