# Web prototype

`index.html` is the original browser prototype (2026-12-12) of the
Tab5 x2 minicar race: both screens simulated in one page, spatial
simulation, seam-matched road edges, fixed minicar, outward roll.
Open it in any browser; arrow keys drive, or enable autopilot.

The firmware in `../firmware/` ports this logic to C
(`race_core.c` = physics/course, `render.c` = seam projection).
