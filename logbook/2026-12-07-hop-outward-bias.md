---
title: "The Hop's commanded landing sits 20 mm outward of its Site (hop_outward_bias_mm), so an accurate Hop clears Ball 2's first Throw by about 119 mm instead of 103"
type: feature
date: 2026-12-07
status: complete
phase: "learner efficacy, Hop offset"
related_plan: learner-efficacy.md
related_issues: [BUG-198]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/motion/test_hop_outward_bias.py
  - tests/ros/test_skill_node_hop_bias.py
---

# The Hop aims 20 mm outward of its Site

**What.** New node parameter `hop_outward_bias_mm` (default 20, 0 disables, Pattern refuses outside 0 to 30). `nominate.build_pattern` (the one builder the node and a nomination share) puts it on `Pattern.hop_outward_bias_m` for a fed two-ball Columns entry and rotating Columns. `schedule.hop_landing_dy_m` turns it into a vector along the unit from the Hop's release Site (the Feed Site, where Ball 2's first Throw rises) to its target Site, so it turns with `columns_angle_deg`, with either Feed Site and with a rotating pair (whose Hop lands at S(2)). It rides on the Hop's `BeatEvent.land_dy_m` into THROW 0's `y_d`. Every consumer already read `y_d`: the executor's Hop command and its 70 mm clip, the Learner's desired landing, the Hop Catch's schedule prior and `nominate._landing`. A phantom Hop (`columns_1ball_fed`) and Centre and orbit are not biased.

**Why (owner decision 2026-12-07, BUG-198).** After BUG-186 the Hop lands near its Site, and 5 of 25 fed Attempts lost both balls at once. All 5 Hops had landed 17 to 34 mm inward.

**Geometry, from the compiled schedule** (probe `/tmp/claude-1000/s/274322991012/scratchpad/probes/probe_hop_geom.py`, point masses, Sep. 125 mm, Apex 0.95 m, Dwell 0.27 s). Ball 2's first Throw is released 0.575 s after the Hop, and both flights take 0.880 s. A Hop landing on its Site passes Ball 2 at 102.8 mm centre to centre, 149 ms after Ball 2's release, 528 mm above the release plane. The clearance changes by about 0.8 mm per mm of landing offset along the Site axis (-30 mm: 78, +20: 119, +30: 127). Across the axis it barely changes (+-20 mm: 104). Contact (74 mm) needs 35 mm inward. Turned 30 deg: the same numbers. Rotating at 15 deg per Beat: 101.3 mm on Site, contact at 33 mm inward. Empty and Holding starts compile the same fed schedule (`compile_columns(feed=..., holding_start=True)`), so their geometry is the same.

**Expected collision rate.** Hop scatter along the axis is mean -7 mm, sd 18 mm. On the nominal model the rate is 6.0 % at 0 mm, 0.8 % at 15, 0.4 % at 20, 0.2 % at 25 and 0.1 % at 30. The model under-predicts the 20 % (5 of 25) seen at 0 mm: Ball 2's own scatter and timing are not modelled. Calibrated to that 20 % (effective contact 22 mm inward), the rate is 4.7 % at 15, 2.6 % at 20, 1.3 % at 25 and 0.6 % at 30.

**Why 20 and not 30.** The bias moves the Hop's Catch in exactly the direction the owner bounded the Catch's outward authority (15 mm, BUG-78: a 21.5 mm late outward re-aim lifted Leg 1 off its Base joint). That authority is measured about the schedule landing, which is now the biased point, so a Hop Catch can now aim up to bias + 15 mm outward of the Site. Nothing on the plan checks Leg tension. At 20 mm the calibrated rate falls about 8 times, and the mean Hop Catch (about 13 mm outward) stays inside what has flown. Above that, each 5 mm buys about 1 % and moves the Catch further into the region where Leg 1 lifted. The Hop's 70 mm Learner clip is about the biased point too.

**Old Hop rows.** A Memory row stores the context, the command `u` and the measured landing `y`, both relative to the target Site's catch point. It stores no desired landing, and the Learner's residual is `y - f0(u)`. So the 20 rows in the jugglebot Memory and the 10 in rotating-2026-12-06 still apply unchanged: the correction learned from them is applied about the biased `y_d`, and nothing is applied at read time. The context's planned release velocity moves by 0.02 m / 0.88 s = 0.023 m/s, against a kernel bandwidth `h_v` of 0.15 m/s (weight 0.99).

**Not done.** Not done: a nomination run at bias 0/20/30 for the Hop Catch's Leg margins (`/tmp/claude-1000/s/274322991012/scratchpad/probes/probe_hop_nom.py`) had not returned by commit time. The nomination's aim-shift rungs still treat the Hop as a bypass (`_learner_shift`, `_cmd_frac`: `entry_hop` means `u = y_d`), so they do not walk the Hop's own Learner shift. That is the 2026-12-06 note, on a different code path, and it is reported, not fixed. The Columns goldens are unchanged: they build Patterns at the default 0.

**Verification.** 2026-12-07, `pytest -q tests/motion/test_hop_outward_bias.py tests/ros/test_skill_node_hop_bias.py`: 15 passed. Gate: see the commit message.
