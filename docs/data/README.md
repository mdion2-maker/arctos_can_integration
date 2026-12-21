# Session data

Raw traces behind the [Engineering Log](../Engineering_Log.pdf), one folder per session.
Each CSV is gzipped (`zcat file.csv.gz | head`). Columns are time, raw encoder counts
(16384 per motor turn), joint degrees and the IO byte, per joint moved.

| Folder | Session |
|---|---|
| `2026-11-20_joint_c/` | Joint C gearbox and belt runs; B/C wrist pairs. |
| `2026-12-04_c_rebuild/` | C rebuilt; belt-off and belt-on cycles; B and A checks. |
| `2026-12-04_wrist/` | Wrist: B cycles, sensor probes and short rolls. |
| `2026-12-21_endstops/` | Endstop magnets on A, B and C. |
| `2026-12-21_roll/` | Wrist roll: loose belts, the once-per-turn roll sensor. Has its own `scripts/`. |
| `2026-12-21_calibration/` | Endstop pass, all six joints zeroed, pick-and-place. Has its own [README](2026-12-21_calibration/README.md) and `scripts/`. |

Scripts saved alongside the data are a record of how it was taken. Some use temporary paths
and are not general tools; the maintained tools are in
`ros2_package/arctos_can_control/arctos_can_control/`.
