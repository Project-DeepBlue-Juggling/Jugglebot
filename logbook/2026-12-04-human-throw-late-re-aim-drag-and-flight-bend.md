---
title: "Human Throws after the Sitting of 2026-12-02: a late second re-aim cannot be built inside the limits, drag 0.055 does not help, and the bend in the lobs is neither a sand wobble nor a frame tilt"
type: investigation
date: 2026-12-04
status: complete
phase: "Sitting follow-up"
related_plan: human-partner-juggling.md
related_issues: []
files_changed:
  - tools/probes/human_catch_replay.py
  - logbook/2026-12-04-human-throw-late-re-aim-drag-and-flight-bend.md
  - logbook/INDEX.md
---

# Human Throws: late re-aim, drag and the bend in the flight

Follow-up to `2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md`. The owner approved two changes on 2026-12-03 (a late second re-aim for human Throws, and `landing_drag_k` 0.055) and proposed that the bend in the lobs comes from the sand in the balls. Four offline units tested these on the 2026-12-02 flights. Nothing was flown and no robot code changed.

## Findings

**Late second re-aim.** A re-aim asked at lead L takes effect 0.225 s later (`LEAD_S`, 9 Knots: 3 for the wire read and a 0.150 s solve budget; the solve takes 40 to 130 ms). The executor's fences put the floor at 0.35 s of lead for any re-aim (the 0.125 s contact window) and at 0.425 s for a second one (`RESEND_SECOND_MIN_WINDOW_S`). At 0.30 s of lead the Cup would have 75 ms to move 45 mm, more than 3.4e6 mm/s^3 of jerk against the 200,000 limit.

Replay of the 21 aimed Catches through the real policy, `compile_human_catch`, `check_segment` and `install_segment` at the Sitting limits (Leg 600 / 5200 / 200,000, Hand 4500), aims inside 35 mm of the true crossing: flown 4, replay as today 3, drag only 4, late re-aim only 4, both 4. The counts are the same with the late window opening at 0.43 s or at 0.35 s. Of 8 late re-aims that reached the planner, 2 installed and 6 were refused `LIMIT_JERK` although they asked for 10 to 16 mm.

The late Fit is good: with the Cup exactly on the Fit, 8 of 21 would be inside 35 mm at 0.43 s and 14 of 21 at 0.30 s. The correction arrives too late to act on.

**Drag 0.055.** On the first aim it made 7 flights better and 10 worse, mean error unchanged at 53 mm; 6 of the 8 kept Catches got worse and one left the 35 mm circle. Only the human Throw path reads `landing_drag_k`.

**Sand wobble.** The ball is fully taped; Mocap tracks one blob at 300 Hz with about 0.1 mm of white noise. After a free degree-4 polynomial per axis the residual is about 0.2 mm rms in every flight, with no periodic line above 0.3 mm; an injected 1 mm sinusoid at 3 to 12 Hz leaves 0.6 to 0.7 mm. Explaining 51 mm needs 1 to 4 mm at 3 to 12 Hz. Refuted at 2 Hz and above; below about 1.5 Hz the trend absorbs it and the data cannot tell.

**What the flights show.** A smooth horizontal acceleration of 30 to 270 mm/s^2 (median 180) with a consistent direction: the 22 lobs average (124, 44) mm/s^2 in the Mocap world frame, per-flight sd (120, 92).

**Frame tilt.** The robot's own Throws of the same evening (37 Columns flights, same fitter) show a constant world-frame horizontal acceleration of (+9.5, +43.8) mm/s^2, sem (4.7, 5.7): 0.26 deg, steady across the two launches. That removes about 5 of the 51 mm on the lobs. A tilt of 1 deg is refuted. The configured gravity vector (43, 83) was not in force: the launch logs show the Tracker running on the plumb line's vector, (12.5, 20.1) mm/s^2 on the human Throw launch, so the Fit's gravity direction needs no separate check (owner, 2026-12-04).

**Vertical.** Both sets fit a vertical acceleration 0.7 to 1.1 % short of 9810 mm/s^2 at the textbook drag coefficient. A drag about 3.7 times the textbook value makes the Columns flights exactly 9810 and cuts the lobs' excess deceleration along their heading from -108 to -42 (sem 24) mm/s^2. A Mocap z-scale error fits equally well.

**Ball still in the hand (owner's question, 2026-12-04).** Refuted for the Fit. In 22 of 22 lobs the Fit the robot aimed with holds no sample from before release: `_detect_parabolic` promotes a track only after 3 samples within 3000 mm/s^2 of free fall, and the Fit starts a median 32 ms after release (12 to 75). Refitting with only samples at least 20 ms after release leaves the median error at 50.8 mm (per lob at most 1.9 mm of change). The track, not the Fit, starts 60 to 225 ms before release.

## Discussion

Three hypotheses were withdrawn.

1. *A 0.30 s re-aim is a small move* (this Session, 2026-12-03: "40 to 50 mm in 0.3 s, about 1 m/s^2"). Wrong: it left out the 0.225 s between ask and effect. No single number unlocks it; `LEAD_S`, the contact window and the jerk limit would all have to move, and the last by more than ten times.
2. *Drag 0.055 doubles the aims inside 35 mm* ("4 to 8 of 21"). That came from a simplified estimate whose median moved 2 mm: a threshold effect. The replay through the real policy shows no gain.
3. *The frame is tilted about 1 deg against gravity* (this Session, from the consistent direction of the lobs' acceleration). The Columns flights show 0.26 deg.

What is left is unexplained: a per-flight horizontal acceleration that cannot be identified from the first 0.2 to 0.3 s of a flight (fitted sd 267 against a true 112, correlation about 0.1). A pooled constant takes the early-Fit median miss from 51 to 41 mm at 0.6 s of lead, from one evening and one thrower. That is not enough to build into the Fit. A single world vector and a heading-aligned model cannot be told apart because all lobs came within a 45 deg fan.

The replay is harsher than the robot: it refused 5 re-aims near 0.5 s of lead that the robot installed live. A trial with the existing parameter `human_catch_reaim_min_lead_s:=0.43` would measure the robot's real install rate between 0.43 and 0.49 s.

Not checked: the camera count per flight and any centroid bias; the 2026-11-30 and 2026-12-01 bags (their Fits would have to be regenerated).

## Fix

None to the robot. `tools/probes/human_catch_replay.py` now applies the executor's second re-aim fence, which it lacked (no effect while one re-aim per Throw is the limit), and records each re-aim asked.

## Verification

- 2026-12-03, `flock /tmp/jugglebot-tests.lock python -m pytest tests/tracking/test_human_catch_replay.py -q`: 12 passed. That file is the probe's only reader among the tests (`grep -rn human_catch_replay`).

## Owner decisions

- The late second re-aim: drop it, or fly the 0.43 s trial.
- `landing_drag_k`: recommended to stay 0.
- A spin trial at a Sitting (lobs without spin, lobs with heavy backspin, one ball without sand) would show whether the bend follows the spin.
- Decided 2026-12-04: the 0.43 s trial and the spin trial go on the next robot Sitting (IDEA-16); the gravity vector is the plumb line's and is not re-measured.
