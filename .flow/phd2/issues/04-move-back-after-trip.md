# Move back after a motion-limit trip

Kind: build
Status: open
Theme: cloud-walk-off
Blocked by: 01

## Why

Release 1 only holds after a trip; the mount stays where the committed motion left it. Undoing the net commanded motion was dropped from release 1 because the first design for it was unworkable (recovery moves bypass the limits, and the commanded motion is not a reliable record of where the mount went). Revisit once release 1 has run on real nights.
