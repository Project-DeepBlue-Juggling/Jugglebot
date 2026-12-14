---
id: BUG-84
kind: bug
title: Hand stalls at the 70 A clamp mid-dive, probably on a Ball under the Cup, and the next launch comes up slow
status: in_progress
created: '2026-11-07'
updated: '2026-12-14T09:40:32Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: local
diagnosis: hypothesis
area: hand
blocked_by: []
links:
- map/bug-hand-overshoot-at-apex-1-35-saturated-the-stepped-brake-at.md
- logbook/2026-11-18-sitting-debrief.md
- logbook/2026-11-20-sitting-debrief.md
- logbook/2026-11-30-sitting-debrief.md
- logbook/2026-12-02-sitting-debrief.md
- logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: jugglebot-b1
night_skip: owner-session
night_skip_on: '2026-12-10'
night_skip_note: Stalled again 2026-12-09 19:24 (70.1 A, ball under the Hand, finder saw no marker). Closing it or naming what is left is yours.
---

Four times in the captures, the Hand stopped dead mid-dive and pressed down at the 70 A clamp for about 100 ms, with no fault. The owner believes a Ball was stuck under the Hand at the 2026-11-07 event, though not with certainty. For the three stalls of 2026-11-13 the cause is confirmed (see Progress): a Ball trapped under the Hand, seen in raw mocap markers and in the replay. The four earlier events remain unmeasured.

## Evidence

| when | stopped at (rev) | iq setpoint peak (A) | nearby in the log |
|---|---|---|---|
| 2026-11-06 15:18:04 | 2.48 | -69.9 | a Ball missed 0.69 s earlier |
| 2026-11-06 15:25:19 | 2.52 | -69.9 | Throw 27 missed 0.03 s earlier, Attempt ended in a mode change 1.5 s later |
| 2026-11-06 15:35:57 | 2.38 | -69.9 | Attempt ended on mode ERROR 0.9 s later |
| 2026-11-07 16:17:19 | 1.97 | -69.93 (-72.27 measured) | a Ball landed about 89 mm from its aim point about 0.7 s earlier |

- **Shape:** the Hand dives at about -45 rev/s, slows from near 3 rev while iq is still small, then holds within 0.01 rev.
- **Effect on the next Throw:** on 2026-11-07 the launch reached 107 of its commanded 128 rev/s and the Ball topped out at 0.99 m against about 1.12 m. It was still caught.
- **Count:** one in the 397 launches of the 2026-11-07 Sitting. None in the other captures since 2026-11-03.

## Open questions

- Is it always a Ball? A Ball's diameter would fit a stop 2 to 2.5 rev above the floor, but nobody has confirmed one on 2026-11-06.
- During the 2026-11-06 stalls the command sat exactly 2.00 rev below the Hand. That matches the firmware's +/-2.0 rev Hand lead clamp named in the `hand_stream_bench.py` docstring, so it is a consequence of the stall and not a separate fault.
- No guard acted. As filed in BUG-56, the FW 36 stall guard covers the ACTIVATE and HAND_MOVE_TO ladder, and it needs 300 ms.

Sources: `~/.ros/log/2026-11-07-16-15-21-645789-jetson-2503132/launch.log`, `temp/hand_capture/hand_capture_20261107_161525.csv`, and the 2026-11-06 captures 151412 and 153512. Found while checking BUG-57.

## Progress

- 2026-11-13: Three new instances 2026-11-13 (12:02:17.66, 12:08:30.63, 13:15:22.69), all CONFIRMED as a Ball trapped under the Hand: raw unlabelled mocap markers 65-85 mm below the Hand, static at the stall instant; the owner saw it in the replay.
- 2026-11-13: The 13:15:22 one latched the Hand MAX_DEVIATION guard and self-recovered in 7.2 s. Found with tools/trapped_ball_finder.py; the Tracker-only read had missed it (it drops a Ball after it jostles on the Platform).
- 2026-11-18: 2026-11-18 debrief: no Hand stall at the current clamp in any of the five bags (trapped_ball_finder on all five); no event today, which is no evidence either way.
- 2026-11-20: Sitting of 2026-11-20: one new instance, launch 2 13:52:36.69, Hand at 2.08 rev, 72.3 A for 0.09 s with a trapped marker coinciding (temp/logs/trapped_2026-11-20_13-48-32.txt). Launch 1's scan sees no trapped marker at any stall (cannot see).
- 2026-11-27: Confirmed for one event, Sitting 2026-11-27 14:04:14: a missed Columns Ball rolled under the Hand and the Hand stalled on it at 72.6 A peak (pos 1.27 against cmd 0.07 rev); trapped_ball_finder matches the marker to that Ball. The live warning (FEAT-50) fired at 14:04:13.971, 0.16 s before the stall, and nothing acts on it.
- 2026-11-27: Owner decision 2026-11-27: no automatic response to the under-Hand warning (FEAT-71 dropped); the stall protection is relied on as it is. The warning stays as an operator and debrief aid.
- 2026-11-28: Sitting 2026-11-28 12:31, Attempt 4: Hand held up on a Carry descent at 1.66 rev, 67.2 A for about 90 ms; the finder reports TRAPPED MARKER COINCIDES at (21, 3, -41) mm, Ball 58 (the lost Ball 2 of that Feed), which dwelt under the Hand 0.6 s earlier. Too short for the stall guard; motor temperature unchanged.
- 2026-11-29: 2026-11-28 evening: second trapped-Ball Hand stall of the day, 19:49:56.776-.873, Hand at 1.64 rev against a command of 0.07, peak 69.8 A, trapped marker coincides at (-33, 40, -2) mm, Ball 107 (step 9 Attempt 6; first was 12:35:40, 67.2 A)
- 2026-11-30: Sitting of 2026-11-30: two Hand stalls coincide with a trapped marker (tools/trapped_ball_finder.py): 20:09:24 at 71.5 A (Ball 283, turned Columns 45 deg) and 20:20:44 at 68.3 A (Ball 453, rotating Columns 20 deg). Both followed an inward miss of Ball 2 and cleared by themselves.
- 2026-12-02: Sitting of 2026-12-01 (flown 2026-12-02): trapped-Ball scan of the three bags found no marker under the Hand; at the four Hand SPINOUT events it reads cannot see, and the Hand's telemetry shows no stall during the dive. No evidence either way for this Item.
- 2026-12-03: Sitting of 2026-12-02: the trapped-Ball scan confirms a marker under the Hand at three 70 A Hand stalls in Columns (launch 1 Attempts 3 and 7, launch 2 Attempt 6) and the human_catch unit finds the same at both Hand jams of launch 3 (Catches with a Fit error of 77 and 62 mm).
- 2026-12-03: Bag analysis 2026-12-03: at both Hand jams of the human Throw launch of 2026-12-02 the ball passed outside the rim (true miss 72 and 89 mm) and a marker sat under the Hand for 1.2 to 1.3 s.
- 2026-12-06: Sitting 2026-12-06: confirmed for one event. Hand stall 12:51:45.10, 69.8 A, position 1.55 against command 0.36 rev, and tools/trapped_ball_finder.py says TRAPPED MARKER COINCIDES: an unlabelled marker under the Hand at (-42, 53, 0) mm for 0.82 s, traced to Ball 196. It ended Columns Attempt 11 (owner: Ball 2 jammed under the Hand).
- 2026-12-06: Confirmed again 2026-12-06 15:46:30: Hand stalled at 2.08 rev against 0.14 commanded, 70.5 A for about 130 ms, finder TRAPPED MARKER COINCIDES with Ball 458, recovery 6.9 s, motor 42.3 C peak
- 2026-12-06: Open owner question 2026-12-06: the armed plan played on 83 ms after detection and its upward stroke (up to 50.9 A) freed the Ball; acceptable, or should the detector's fire edge freeze the Hand lane
- 2026-12-07: Owner 2026-12-06: the upward stroke after a detected jam is accepted; keep as is.
- 2026-12-09: 2026-12-09 19:24:13: Hand stall 70.1 A for 156 ms (pos 2.42 rev vs cmd 0.40) in rotating Attempt 6, 0.2 s after Ball 1 landed 131 mm off on the Platform; the operator saw a ball jammed under the Hand; the finder cannot see a marker. No Guard, motor 35 C.
- 2026-12-10: Another instance on 2026-12-09 22:38:20 (launch 2, goal 1): the Catch dive pressed on Ball 13, a low miss under the Cup; peak 67.5 A, pos 1.84 against cmd 0.77 rev; trapped marker coincides. 1 stall in 107 human Throws; no Fault.
- 2026-12-14: Sitting 2026-12-14: one Hand stall at 18:21:28 (74.6 A, command 2 rev from position) and the trapped-Ball scan puts a marker at (18, 42, -11) mm in the same 0.25 s, traced to Ball 4. The owner saw a Ball briefly jammed under the Hand in that Attempt. Confirmed for this event.
