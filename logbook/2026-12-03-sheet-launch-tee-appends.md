---
title: "Sitting sheet: a launch step's tee must append, so a relaunch within the step keeps the first launch's log (IDEA-33)"
type: feature
date: 2026-12-03
status: complete
phase: "Night Shift 2026-12-03"
subsystem: tooling
files_changed:
  - mapkit/sheet.py
  - tests/sim/test_mapkit_sheet.py
---

# Sitting sheet: a launch step's tee must append (IDEA-33)

**What.** `mapkit sheet check` (`_check_shell` in `mapkit/sheet.py`) now refuses a tee in a launch action (an action whose command or text holds the launch command) unless it appends: `-a` in a short-flag cluster (`-ia`, `-ai`, `-i -a`) or `--append`. The tee regex now captures the flags, including long ones; before, `tee --append <path>` would have read `--append` as a relative path. The app's live re-check (`live=True`) skips it, like the other authoring rules, so flown sheets are not bannered. The flown sheets under `map/sheets/` keep their `tee -i`, so a by-hand `python -m mapkit sheet check` of one now fails by design; no test or other caller runs that check on them.

**TKT-122 (Night Shift 2026-12-04).** The owner chose option 1, both audit fixes. 1: the rule reads each action on its own, so a launch step that tees another command with `-i` in a second action is no longer refused for that tee. 2: the tee path cannot start with a dash, so a bare `tee -ia` with no path is no longer read as a tee to `-ia`.

**Why.** On 2026-12-02 a fault ended launch 2 of sheet 2026-12-01-robot inside step 15. Repeating the step's `tee -i` command would have overwritten the first launch's log, so the operator invented a name. With `-a` the operator repeats the command as written. `tools/sitting_times.py` and the debrief read each launch's own `launch.log` under the ROS log directory, so no reader changes. The matching sentence in `.claude/commands/sitting-sheet.md` is left for a day Session: the Night Shift cannot edit `.claude/`.

## Verification

- New `test_a_launch_steps_tee_appends`, and `test_actions_must_suit_zsh_and_any_working_directory`'s clean launch tee is now `tee -ia`. Fail-before (2026-12-03, `mapkit/sheet.py` at HEAD, `night_shift_nonet.sh timeout 300 python -m pytest tests/sim/test_mapkit_sheet.py -q -p no:cacheprovider -k "tee_appends or zsh"`): **1 failed, 1 passed**.
- Scoped (2026-12-03, `night_shift_nonet.sh timeout 900 python -m pytest tests/sim/test_mapkit_sheet.py tests/sim/test_sitting_debrief_protocol.py tests/sim/test_sitting_sections.py -q -p no:cacheprovider`, every importer of `mapkit.sheet`): **161 passed in 22.60 s**.
- TKT-122 fixes: new `test_the_launch_tee_rule_reads_each_action_and_a_tee_with_no_path`. Fail-before (2026-12-04, the fixes stashed, `night_shift_nonet.sh python -m pytest -q tests/sim/test_mapkit_sheet.py -k each_action`): **1 failed**; with fix 1 alone it still fails on the no-path assertion. Scoped (2026-12-04, `night_shift_nonet.sh python -m pytest -q tests/sim/test_mapkit_sheet.py tests/sim/test_sitting_sections.py tests/sim/test_mapkit_no_ros.py`): **94 passed in 15.64 s**.
- The merge gate (`tools/night_shift_gate.py`) runs `./run_tests.sh --full` and the map app's suite against this `mapkit`.
