# Keep the previous guide star on a guiding restart

Kind: build
Status: open
Theme: cloud-walk-off
Blocked by: 01

## Why

After a restart in cloud, AutoFind picks the brightest candidate, which can be a cloud blob or a star about to be covered. Restarting on the star (and secondaries) PHD2 was just guiding on, near the lock position, avoids that. Needs design: how long a remembered star stays valid, how it is re-acquired, and what happens when it is not found.
