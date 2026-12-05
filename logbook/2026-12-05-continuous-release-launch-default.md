---
title: "The continuous Hand release is the launch default: jugglebot_launch.py passes release_acc_step false after the FEAT-77 A/B came back inconclusive (owner decision)"
type: feature
date: 2026-12-05
status: complete
phase: "FEAT-77 (release shape A/B)"
subsystem: motion
related_entries:
  - 2026-12-04-release-shape-parameter.md
  - 2026-12-05-nomination-release-shape.md
files_changed:
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
---

# The continuous release is the launch default

**What changed.** The launch argument `release_acc_step` defaults to `false`, so the robot flies the continuous Hand release (C-HAND-5's `false` branch) unless launched with `release_acc_step:=true`. Nothing else moved: `trajectory_node`'s own parameter default and `unified_cycle.RELEASE_ACC_STEP` stay `True`, so the tests, the sim gate and any offline planning without a live `trajectory/status` still plan the step. The live switch (`ros2 param set /trajectory_node release_acc_step true`) and the `RELEASE_ACC_STEP` / `RELEASE_SHAPE_MIXED` refusals are unchanged. **Needs** `colcon build --packages-select jugglebot` (the launch file is installed as a copy).

**Why.** Owner decision, 2026-12-05, after the FEAT-77 Sitting (bag `2026-12-05_18-46-35`, 50 fitted Throws per shape). Variance ratio, continuous over step, about each Attempt's own mean: vertical launch speed 1.00 (F 95 % interval 0.54 to 1.88), lateral x 0.55 (0.30 to 1.04), lateral y 1.27 (0.68 to 2.39), Apex height 0.85 (0.47 to 1.57). Inconclusive: no shape is shown better. The owner chose to fly the continuous shape so that later Sittings accumulate Attempts with it, and to compare again with more data. The Item carries the full result.

**Control-system walk-through.** A launch with no argument now gives `trajectory_node` `release_acc_step=False` at start. Its status carries `'false'`, skill_node latches it per goal, nomination and every install plan the continuous shape, and one shape holds for the whole goal. At a release the Cup acceleration is pinned to free fall, no brake seed is declared and C-HAND-6's top margin is not applied, as flown through 2026-11-01 and in the three continuous Attempts of this Sitting. Measured there: Hand peak in Columns 10.18 to 10.23 rev against a planned 10.14 to 10.15 (planner top 10.45, firmware clip 10.501), Hand current 37 to 41 A at 12 Hz sampling.

**Known residuals.** (1) The continuous shape costs about 650 rev/s^2 more Hand acceleration, so some goals admitted with the step are refused: Columns 125 mm / Dwell 0.27 / Apex 1.15 is refused `HAND_LIMIT_ACC` (4658 against 4500 rev/s^2, offline sweep 2026-12-05). A refusal lands before any motion. (2) Only Columns at Sep. 75 to 125 was swept offline at today's limits; other Patterns flew this shape until 2026-11-01 under older limits and are not re-checked. (3) A Hand SPINOUT ended one continuous Attempt (18:53:08, stalled mid-stroke at 4.1 rev at the current limit); the longer stroke is not implicated and the cause is not found. (4) The module default and the launch default now differ on purpose; a stale interfaces build, or a nomination with no fresh status, plans the step and the first request is refused `RELEASE_ACC_STEP`.

**Verification.** Gate (`flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`, run 2026-12-05 after the last code edit): parallel phase 966 s with ONE failure, serial phase 59 s clean. The failure was `tests/sim/test_glossary_avoid_words.py::test_no_avoid_words_in_live_docs`, two avoid-words in the FEAT-77 Item text (one already on main since the instructions rewrite, one new). Both were reworded, a Markdown-only edit, and the readers of the changed paths were rerun (`flock /tmp/jugglebot-tests.lock pytest -q tests/sim/test_glossary_avoid_words.py tests/sim/test_map_items.py tests/sim/test_sitting_sections.py tests/sim/test_mapkit*.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py`, run 2026-12-05): 362 passed in 46.75 s. The whole gate was not rerun after that rewording. No test reads the launch argument's default; the continuous shape itself was flown in three Attempts of the Sitting above.
