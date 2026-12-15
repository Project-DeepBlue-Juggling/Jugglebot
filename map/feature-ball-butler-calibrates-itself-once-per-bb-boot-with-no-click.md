---
id: FEAT-88
kind: feature
title: Ball Butler calibrates itself once per BB boot with no click
status: inbox
created: '2026-12-15'
updated: '2026-12-15T16:22:32Z'
owners: []
priority: medium
effort: s
hardware: robot
owner: hands
radius: subsystem
area: ball-butler
blocked_by: []
links: []
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-16'
night_skip_note: Landed on main 2026-12-15 behind bb_auto_calibrate (default on); unflown, its Sitting section is ready.
---

Ball Butler calibrates itself once per BB boot with no click (owner decisions 2026-12-14). The orchestrator fires bb/calibrate as soon as BB is Idle after a boot, mocap is ready, no juggle goal, Throw, Feed or BB accuracy-calibration session runs and the robot is not in FAULT. Homing no longer calibrates BB. Landed on main 2026-12-15, switch `bb_auto_calibrate` (launch argument and orchestrator parameter) default on; unflown. Logbook: 2026-12-15-bb-auto-calibrate-on-boot.

## Sitting

- setup: armed
- why: the first flight of the Ball Butler auto-calibration: one sweep per BB boot, never during a goal, and the after-Homing calibration gone.
- do:
  - Launch with mocap running and BB powered off. Home: the robot must go BOOT, HOMING, IDLE with no BB calibration line.
  - Power BB on. Within a few seconds of BB reaching Idle the launch log and the GUI log must show `BB auto-calibration: starting sweep (BB booted, mocap ready)` (or `BB connected`), one sweep, then `BB auto-calibration: done`.
  - Reboot BB (power-cycle it). Confirm exactly one more sweep and one more calibration line.
  - Activate, then start a Columns goal and power-cycle BB while the goal runs. The log must show `BB auto-calibration: waiting (a juggle goal is running)` and no sweep until the goal's end line, then one sweep.
  - Press Calibrate in the GUI once: the manual path must still sweep.
- pass: one auto sweep per BB boot, none during the Columns goal, none from Homing, the manual Calibrate still works, and no FAULT from any calibration.
- record: every `BB auto-calibration:` line word for word with its clock time, the Columns goal's end line, and the bag directory.
- minutes: 15
