---
title: "The Hop's commanded landing sits 15 mm outward of its Site (hop_outward_bias_mm), so an accurate Hop clears Ball 2's first Throw by about 115 mm instead of 103"
type: feature
date: 2026-12-07
status: complete
phase: "learner efficacy, Hop offset"
related_plan: learner-efficacy.md
related_issues: [BUG-198]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/motion/test_hop_outward_bias.py
  - tests/ros/test_skill_node_hop_bias.py
---

# The Hop aims 15 mm outward of its Site

**What.** New node parameter `hop_outward_bias_mm` (default 15 since the owner's follow-up of 2026-12-07, first written as 20; 0 disables, Pattern refuses outside 0 to 30; applies to equal-Apex Patterns only, never high-low). `nominate.build_pattern` (the one builder the node and a nomination share) puts it on `Pattern.hop_outward_bias_m` for a fed two-ball Columns entry and rotating Columns. `schedule.hop_landing_dy_m` turns it into a vector along the unit from the Hop's release Site (the Feed Site, where Ball 2's first Throw rises) to its target Site, so it turns with `columns_angle_deg`, with either Feed Site and with a rotating pair (whose Hop lands at S(2)). It rides on the Hop's `BeatEvent.land_dy_m` into THROW 0's `y_d`. Every consumer already read `y_d`: the executor's Hop command and its 70 mm clip, the Learner's desired landing, the Hop Catch's schedule prior and `nominate._landing`. A phantom Hop (`columns_1ball_fed`) and Centre and orbit are not biased.

**Why (owner decision 2026-12-07, BUG-198).** After BUG-186 the Hop lands near its Site, and 5 of 25 fed Attempts lost both balls at once. All 5 Hops had landed 17 to 34 mm inward.

**Geometry, from the compiled schedule** (probe `/tmp/claude-1000/s/274322991012/scratchpad/probes/probe_hop_geom.py`, point masses, Sep. 125 mm, Apex 0.95 m, Dwell 0.27 s). Ball 2's first Throw is released 0.575 s after the Hop, and both flights take 0.880 s. A Hop landing on its Site passes Ball 2 at 102.8 mm centre to centre, 149 ms after Ball 2's release, 528 mm above the release plane. The clearance changes by about 0.8 mm per mm of landing offset along the Site axis (-30 mm: 78, +20: 119, +30: 127). Across the axis it barely changes (+-20 mm: 104). Contact (74 mm) needs 35 mm inward. Turned 30 deg: the same numbers. Rotating at 15 deg per Beat: 101.3 mm on Site, contact at 33 mm inward. Empty and Holding starts compile the same fed schedule (`compile_columns(feed=..., holding_start=True)`), so their geometry is the same.

**Expected collision rate.** Hop scatter along the axis is mean -7 mm, sd 18 mm. On the nominal model the rate is 6.0 % at 0 mm, 0.8 % at 15, 0.4 % at 20, 0.2 % at 25 and 0.1 % at 30. The model under-predicts the 20 % (5 of 25) seen at 0 mm: Ball 2's own scatter and timing are not modelled. Calibrated to that 20 % (effective contact 22 mm inward), the rate is 4.7 % at 15, 2.6 % at 20, 1.3 % at 25 and 0.6 % at 30.

**Why 20 and not 30 (first decision; the default is now 15, see the follow-up below).** The bias moves the Hop's Catch in exactly the direction the owner bounded the Catch's outward authority (15 mm, BUG-78: a 21.5 mm late outward re-aim lifted Leg 1 off its Base joint). That authority is measured about the schedule landing, which is now the biased point, so a Hop Catch can now aim up to bias + 15 mm outward of the Site. Nothing on the plan checks Leg tension. At 20 mm the calibrated rate falls about 8 times, and the mean Hop Catch (about 13 mm outward) stays inside what has flown. Above that, each 5 mm buys about 1 % and moves the Catch further into the region where Leg 1 lifted. The Hop's 70 mm Learner clip is about the biased point too.

**Old Hop rows.** A Memory row stores the context, the command `u` and the measured landing `y`, both relative to the target Site's catch point. It stores no desired landing, and the Learner's residual is `y - f0(u)`. So the 20 rows in the jugglebot Memory and the 10 in rotating-2026-12-06 still apply unchanged: the correction learned from them is applied about the biased `y_d`, and nothing is applied at read time. The context's planned release velocity moves by 0.02 m / 0.88 s = 0.023 m/s, against a kernel bandwidth `h_v` of 0.15 m/s (weight 0.99).

**Equal Apexes only (follow-up, same day).** The gate (`./run_tests.sh --full`, 2026-12-07) went RED on six `columns_highlow` nominations through the node, refused at the 20 mm default. Diagnosis (full nomination, apex 1.0/0.9 m, Sep. 125 mm, rung 0): the Hop THROW is fine at both biases (margin 0.444 and 0.443). What the bias worsens is the Hop's own Catch (skill 2: margin 0.308 to 0.185) and the Ball 2 Catch chained after it (skill 3, acceleration: -0.081 to -0.330, so LIMIT_ACC at leg 1, t = 0.100 s, at rungs -20/0/+10 instead of only the -20 rung). The collision that motivated the bias was seen with equal Apexes, and high-low's collision geometry was never analysed, so `nominate._hop_bias_m` (the one point `build_pattern` reads, both branches) returns 0 for `columns_highlow` and for any Pattern whose `apex_m_ball2` differs from `apex_m`. The six tests pass unchanged; `test_high_low_is_never_biased_whatever_the_parameter` pins that high-low compiles bit for bit as at bias 0.

**Cost for plain Columns** (nomination path, `nominate.walk_schedule` at rung 0, Sep. 125 mm, Apex 0.95 m, Dwell 0.27 s; the gate reports speed, acceleration and jerk margins only, no Leg tension or reach margin). Margin is the fraction of the binding limit left; peaks are (speed mm/s, acceleration mm/s2, jerk mm/s3).

| Pattern | bias | Hop THROW | Hop Catch (Ball 1) | Next Catch (Ball 2) |
|---|---|---|---|---|
| Columns | 0 | 0.440 jerk (55, 1112, 100772) | 0.235 acc (304, 3738, 111138) | 0.250 acc (304, 3664, 111031) |
| Columns | 15 | 0.448 jerk (60, 1157, 99270) | 0.135 acc (351, 4228, 125445) | 0.119 acc (350, 4307, 129971) |
| Columns | 20 | 0.444 jerk (61, 1165, 100105) | 0.102 acc (367, 4390, 130113) | 0.073 acc (366, 4529, 136363) |
| Columns | 30 | 0.438 jerk (65, 1201, 101203) | 0.020 acc (401, 4790, 136177) | -0.020 MARGIN, refused |
| Rotating, 10 deg | 0 | 0.441 jerk | 0.254 acc (307, 3648, 108272) | 0.256 acc |
| Rotating, 10 deg | 15 | 0.439 jerk (59, 1194, 100987) | 0.153 acc (355, 4138, 122583) | 0.126 acc (349, 4274, 128551) |
| Rotating, 10 deg | 20 | 0.439 jerk | 0.112 acc (371, 4341, 127255) | 0.081 acc |
| Rotating, 10 deg | 30 | 0.438 jerk | 0.013 acc (405, 4824, 132519) | -0.012 MARGIN, refused |

Bias 15 was measured (2026-12-07, probe `/tmp/claude-1000/s/274322991012/scratchpad/probes/probe_hop_nom.py`, same call as the other rows, nominal walk at rung 0 so the aim-shift rule below does not enter): it keeps 0.135 / 0.119 (plain) and 0.153 / 0.126 (rotating) of the acceleration margin, against 0.102 / 0.073 and 0.112 / 0.081 at 20, and clears Ball 2 by about 0.8 x 15 = 12 mm over the 103 mm on Site (about 115 mm). So 20 mm costs about half the Hop Catch's acceleration margin (0.235 to 0.102) and 30 mm refuses the next Catch, which is why 30 is also the parameter's ceiling in practice. Worst-case outward aim of the Hop's Catch, as first landed: the outward re-aim authority (`catch_outward_authority_mm`, 15 mm, hard cap `CATCH_OUTWARD_AUTHORITY_MAX_MM` 15) was centred on `y_d`, the biased point, so the Catch could be aimed 20 + 15 = 35 mm outward of the Site (BUG-78: a 21.5 mm late outward re-aim lifted Leg 1 off its Base joint). Closed by the follow-up below. The Hop THROW's own commanded landing can reach 20 + 70 mm = 90 mm outward (Learner clip), but that is the Throw command, not the Catch aim.

**Follow-up, owner decisions 2026-12-07.** (1) The default is 15 mm (range 0 to 30 unchanged), for the margin cost in the table above. (2) For the Hop's Catch only, the outward re-aim authority is measured from the SITE: the Cup is never aimed outward of the Site by more than `max(bias, catch_outward_authority_mm)`, i.e. the allowance from the scheduled (biased) landing is `max(0, authority - bias)`. At bias 15 and authority 15 the Hop's Catch may not be re-aimed any further outward, and the worst outward aim is 15 mm, not 30 (at the old 20 mm default it would have been 20, not 35). The inward allowance (35 mm from the scheduled point, so 20 mm back through the Site at bias 15) and every other Catch are unchanged; bias 0 is bit for bit as before. The one place: `SkillExecutor._lateral_clip_mm` (executor.py, new `hop_bias_mm` argument, fed by `SkillExecutor._hop_bias_mm` from the Hop THROW's `y_d`, so the bias has one source), reached by every Catch aim and re-aim through `_clamp_lateral_inner`; the nomination's aim-shift stub (`nominate._landing` into `_AimShifts.catch_mm`) takes the same rule. The bias used is the scalar `|y_d[0]|`, not its projection on the Site's outward unit (they differ by under 0.15 mm for a 10 deg rotating pair). INVARIANTS C-CATCH-2 was amended first. Tests: `tests/motion/test_hop_outward_bias.py` (bias 15 / 10 / 20 / 0 at authority 15 allow 0 / 5 / 0 / 15 mm outward and the full 35 mm inward, for both Feed Sites, a turned pair and rotating Columns; a non-Hop Catch keeps 15 / 35; the nomination clip shrinks with the bias).

**Not done.** The nomination's aim-shift rungs still treat the Hop as a bypass (`_learner_shift`, `_cmd_frac`: `entry_hop` means `u = y_d`), so they do not walk the Hop's own Learner shift (the 2026-12-06 note, a different code path; reported, not fixed). No Leg tension or reach check exists on the plan. High-low and unequal-Apex Patterns stay at bias 0 until someone analyses their collision geometry. The Columns goldens are unchanged: they build Patterns at the default 0.

**Verification.** 2026-12-07, `pytest -q tests/motion/test_hop_outward_bias.py tests/motion/test_skills_nominate.py tests/motion/test_catch_reaim_clamp_tolerance.py` (before the default change): 121 passed in 66.09 s. Gate, on tip 1ba964f9 (default 15 plus the Site-measured Catch authority), 2026-12-07, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`: parallel phase 13073 passed, 60 skipped, 1 xfailed in 961.13 s; serial phase 13 passed, 5 failed, all five in `tests/rclpy_smoke/test_rclpy_smoke.py` (the same five-test signature as the previous run, under box load from other sessions' pytest). The same file rerun alone, 2026-12-07, `flock /tmp/jugglebot-tests.lock python -m pytest -q tests/rclpy_smoke/test_rclpy_smoke.py`: 6 passed in 20.45 s. Neither commit touches that file or anything it imports.

- Full gate, quiet box (2026-12-08, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on 05758fcf): **13073 passed, 60 skipped, 1 xfailed in 982.60 s (parallel); 18 passed (serial); RESULT PASS.** The earlier serial-phase rclpy_smoke failures were box load.
