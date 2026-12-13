# Theme: Cloud walk-off

## Goal

When cloud covers the guide star, PHD2 can lock onto noise or a cloud blob and send large corrections that walk the mount many arc-minutes off target, most often right after a guiding restart, when the mass-change history is empty and the distance checker is not yet running. This theme stops that, in three independently tested releases, each opt-in.

## Design so far

- Release 1 caps net commanded motion in a rolling window (default 30″ in 60 s). A pulse pair that could exceed it is withheld and guiding holds for the rest of the session; NINA's Restore Guiding restarts guiding. Clear-sky guiding on both rigs never came near the cap (C11 worst 8.9″, 103APO 15.7″ in 60 s).
- Release 3 is a new star-tracking mode, selectable in settings beside multi-star, so the stock algorithm stays one checkbox away.

## Decisions so far

- [Guiding motion limit](../issues/01-guiding-motion-limit.md): hold only, no move-back in release 1; one window, configurable in the settings dialog; NINA Restore Guiding kept.

## Not yet specified

- A second, slower window (for example 600 s) for slow cloud walks that stay under the 60 s cap.
- A multi-star veto: refuse a correction when the secondary stars disagree with the primary (during the 00:46 walk they disagreed by 10–90 px). May fold into release 3.
- Upstreaming any of this to PHD2.
- The observatory-mcp morning report should report `MOTION LIMIT` lines once release 1 is in use (work in that repository, not here).
- The C11 guide-star HFD rise after the 2026-08-14 guidescope refocus (parked, unexplained).
