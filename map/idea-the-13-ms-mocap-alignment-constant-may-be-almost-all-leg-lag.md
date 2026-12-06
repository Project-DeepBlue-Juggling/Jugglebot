---
id: IDEA-30
kind: idea
title: The 13 ms Mocap alignment constant may be almost all Leg lag, leaving little for Mocap latency
status: inbox
created: '2026-11-27'
updated: '2026-11-27T07:06:44Z'
owners: []
priority: low
effort: s
hardware: none
owner: none
radius: subsystem
area: tracking
blocked_by: []
links:
- bug-legs-trail-the-command-by-13-to-15-ms-on-2026-11-27-against
filed_by: claude
night_skip: low-priority
night_skip_on: '2026-12-06'
night_skip_note: 'Findings 2026-12-06: Leg lag about 13.5 ms, Mocap latency about 0.5 ms (a bound); acting on it is yours, IDEA-28 would pin it.'
---

tools/probes/_bag_time.py aligns /mocap_data to the bridge clock with a 13.05 ms constant measured from body motion against the FK of the executed command. It was read as Mocap latency plus a modelled Leg lag of 1.3 to 3 ms. BUG-151 measured the Leg lag directly on 2026-11-27 at 13.2 ms (sd 0.5, 10 oval Attempts). If both numbers hold, almost none of the constant is Mocap latency (unchecked).

## Wanted

- Re-derive the split from one Sitting's bags that carry RobotState.bridge_stamp: Mocap against encoder FK (no Leg lag inside) and against command FK.
- Say what it means for the live path: the Ball Butler release constants and the bb_calibration lag advisory rest on the uncorrected Mocap stamp, and nothing here changes them without a decision.

## Feasibility (2026-11-28)

- What it would take: one offline pass over a Sitting's bags that carry RobotState.bridge_stamp (2026-11-27 or later). Align /mocap_data to the bridge clock twice, against encoder FK and against command FK, and fit the lag of each. The difference is the Leg lag; the encoder-FK lag is Mocap latency alone. A Night Shift unit can run it read-only under the network fence.
- Effort s, hardware none (bags only), owner none for the measurement. Acting on the result is the owner's call: the Ball Butler release constants and the bb_calibration lag advisory rest on today's uncorrected Mocap stamp.
- Risk: encoder FK carries its own filtering and timestamp delay (the drive's position estimate), so the split may move by a few ms with no ground truth. Read the result as a bound, not a correction, until a second method agrees.

## Findings (2026-12-06)

Night Shift unit (Sonnet), read-only, under the night's network fence.

- Bags: two launches of the 2026-11-27 Sitting (13-49-34 and 14-08-07), RobotState.bridge_stamp valid on every sample. Two more launches of that day timed out and the 2026-12-05 bag had too little motion.
- Method: the Mocap stamp is the /mocap_data envelope stamp corrected by /clock_diag only, with no 13 ms constant. Platform orientation comes from its four markers (Kabsch per frame). The body rate is cross-correlated against encoder FK and against command FK (`estimate_lag` from imu_clock_check.py, 0.2 ms refinement) over 20 s windows of most motion. Only windows with r above 0.8 for both references count (7 windows).
- Encoder FK: 0.6, 0.2, 1.4 ms and 0.2, 0.0, 1.8, -0.6 ms; pooled 0.5 ms (sd 0.9), r 0.86 to 0.96.
- Command FK: 16.2, 11.4, 14.0 ms and 16.0, 12.4, 12.2, 15.6 ms; pooled 14.0 ms (sd 2.0), r 0.86 to 0.92.
- So the Leg lag is about 13.5 ms (sd about 2), in line with BUG-151's 13.2 ms, and the Mocap latency of Platform orientation is about 0.5 ms. Almost none of the 13.05 ms constant is Mocap latency.
- Read it as a bound, not a correction: encoder FK carries the encoder sample age (0 to 10 ms, FEAT-64's ENCODER_AGE would remove it) and the drive's estimate delay, both of which would push the true Mocap latency up. Two launches, one Sitting, orientation only, no position fit. The Ball Butler yaw cross-check noted in `_bag_time.py` disagrees with a figure this low; IDEA-28's physical edge is still the way to pin it.
- Live path: nothing changes. The Ball Butler release constants and the bb_calibration lag advisory rest on the uncorrected Mocap stamp; any change there is your decision.
- Repeat: the one-off script `/tmp/probe_idea30.py` (uncommitted; outputs `temp/probes/idea30_a.json`, `idea30_e.json` in the night clone), about 25 min per long launch under the wrapper.
