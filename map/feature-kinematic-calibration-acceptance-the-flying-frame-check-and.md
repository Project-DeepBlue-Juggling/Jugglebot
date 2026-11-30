---
id: FEAT-27
kind: feature
title: 'Kinematic calibration acceptance: the flying frame check, and a Fit that assumes gravity along -z'
status: complete
created: '2026-10-28'
updated: '2026-11-30T11:05:09Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: hands
radius: subsystem
area: tracking
blocked_by: []
links:
- logbook/2026-11-27-gravity-vector-default-on.md
- logbook/2026-11-29-plumb-line-gravity-vector.md
- logbook/2026-11-30-sitting-debrief.md
parent: learner-generalisation
filed_by: claude
---

Kinematic-calibration acceptance was never finished.

- The flying frame check and the tilt-map recapture after Level (kincal steps 6-7) were never done; `_frame_offset_check` is still live (`skill_node.py:605`).
- `flight_fit` assumes gravity along -z, which gives a +62 mm/s^2 y bias.
- The early Fit lands about 9 mm short in x.
- The Pathway's P2 open questions (centre-pull cause, apex drift) are candidate symptoms of an uncorrected frame tilt; a global residual would otherwise absorb a geometry error.

Acceptance (Destination): the kinematic model, the Robot frame and the Tracker's Fit agree closely enough that the flying frame check passes and `_frame_offset_check` is deleted.

Source entries: [logbook/2026-09-23-kinematic-calibration-design-and-fit-tool.md](logbook/2026-09-23-kinematic-calibration-design-and-fit-tool.md), [logbook/2026-09-23-cup-contact-first-sitting.md](logbook/2026-09-23-cup-contact-first-sitting.md), [logbook/2026-09-29-skill-stack-r4-sitting-3-analysis.md](logbook/2026-09-29-skill-stack-r4-sitting-3-analysis.md)

## Gravity in the Mocap frame (2026-11-26)

Offline, 1,139 free flights from six Sittings (2026-09-29 to 2026-11-22). Outputs: temp/probes/feat27-gravity/.

- Gravity in the Mocap world frame is (+43, +83, -9782) mm/s^2 after removing drag: 0.25 deg toward +x and 0.48 deg toward +y, 0.55 deg in total.
- It belongs to the Mocap frame: the vector held while the robot base moved over 150 mm and through 11 deg of yaw. The Robot frame transform is yaw-only and cannot cause it.
- Cost of assuming gravity along -z, Robot frame: an early Fit lands (-8, -21) mm off and the final Fit (-3, -11) mm. With the measured vector both are within 1.5 mm from 0.2 s of flight on.
- The "early Fit lands 9 mm short in x" is this tilt. Drag is separate and small for Hand Throws (under 6 mm/s^2 sideways).
- Proposed, not built, owner to decide: a config value for the horizontal gravity components used by `flight_fit`, a zero vector reproducing today's landing exactly. Re-levelling the Mocap frame would invalidate the Robot frame template and the kinematic calibration.
- Not checked: which Fit age sets the Cup's final position, whether the Learner has absorbed part of the bias, and why the magnitude reads 9782 against 9806.

## Sitting

- setup: level, armed, bb-fed
- why: QTM was recalibrated after the flights that gave (43.0, 83.0), so the plumb line is the only current measurement of the gravity vector; the 2026-11-29 bag reads (13.3, 19.0), 7.2 mrad away. This Sitting accepts the plumb vector at a launch and flies two equal arms to show what it does to Catches.
- do:
  - Before Activate, with the launch up and the plumb line hanging still, record at least 60 s of bag.
  - Check the launch screen has no `ball_tracker_node` traceback (it died at start-up on 2026-11-29) and read the `Plumb line` lines. Expect `Plumb line PENDING owner acceptance (not applied)` near (13.3, 19.0) mm/s^2. A `not seen yet` or REFUSED line names every reason.
  - Run `python tools/plumb_line_gravity.py <bag>` and read `report.md`: the bracket found in nearly every frame and every window passing quality. Ignore its `FEAT-27 x/y` lines, which compare against the pre-recalibration vector.
  - In the GUI, tick View > Plumb Line and check the string is drawn through the four plumb markers, with a second arrow for the measured vector.
  - Only if the reading is PENDING and the report agrees with it across the recording, accept it with `ros2 service call /plumb_line/accept std_srvs/srv/Trigger`.
  - Confirm the Tracker printed `gravity_world_xy_mmps2 -> (x, y) (plumb line; FEAT-27)`.
  - Put a digital level on the floor where the Mocap L-frame was placed and read both axes.
  - Fly Columns at the usual working point for at least 40 Throws with the vector on.
  - Run `ros2 param set /ball_tracker_node gravity_world_xy_mmps2 "[0.0, 0.0]"` and fly at least 40 Throws on the same Pattern. Keep the Memory.
  - Set `gravity_world_xy_mmps2` back to the adopted values with `ros2 param set /ball_tracker_node gravity_world_xy_mmps2 "[x, y]"` and read it back.
- pass: the launch reads the plumb line within 0.5 mrad of the 2026-11-29 bag's (13.3, 19.0) mm/s^2 and the Tracker applies it after the accept call. With the vector on, Catches are no worse than with it off and re-aims per Catch are no higher.
- record: the bag name, the adopted vector and its tilt x and y in mrad, the line length and swing, whether it was auto-adopted or owner-accepted, the floor level in two axes, the date of the last QTM recalibration if it can be found, the time of each param switch, and per arm the Throws, Catches, re-aims per Catch and landing rms.
- minutes: 45

## Sitting result (2026-11-27 15:08)

- verdict: inconclusive
- notes (split into bullets):
  - These catches generally seemed quite a bit smoother than in Step 18, though the first two attempts ended with a ball that landed just outside of the Cup; landing instead on the Platform. All of the BB feeds were exceptionally smooth. The final attempt was easily the smoothest columns attempt we've ever had. I expect the IMU data will confirm this.
  - (sheet 2026-11-27-robot, step 19) [derived: Plumb lines: no data (step 12 skipped). Vector on from 14:01:33: 94 of 96 caught against 17 of 18 off; landing rms 29.0 mm on against 29.2 mm over 728 earlier vector-off Columns Throws; re-aims per Catch 1.31 on, 1.47 off today, 1.28 historical.
  - Recorded landing error mean 6.4 mm over Throws 31 to 50 and 1.6 mm over Throws 51 to 90, against about 20 mm sd per axis: below 2 mm by Throw 40 is not shown.]

## Sitting result (2026-11-30 22:03)

- verdict: pass
- notes (split into bullets):
  - Observationally, this is definitely quite a bit worse than the Step 19 Attempts. Seemed much more aggressive and jerky, and the catches seemed less smooth. (sheet 2026-11-30-robot, step 20) [derived: Owner flipped the derived verdict to pass at the confirmation (the owner treats the 0.03 mrad and 0.06 re-aim misses as noise).
  - Launch 2 read (7.2, 17.4), 0.64 mrad off, and the accepted (8.2, 17.8) is 0.53 mrad off, against a 0.5 band (launch log 2026-11-30-19-47-17 lines 219, 362); the offline tool on launch 1's bag reads (6.8, 17.1), 0.69 mrad off. The Tracker applied the vector at the accept (line 363). Vector on (step 19): 79 of 81 Catches, 1.04 installed re-aims per Catch. Vector off (step 20): 44 of 49, 0.98.
  - Catches are not worse with it on; re-aims are 0.06 higher. Both misses are marginal and the arms are confounded (8 against 3 Attempts, Feed misses, one LANE_REFUSED).]

## Progress

- 2026-11-26: Offline gravity fit done: the Mocap frame is tilted 0.55 deg from gravity and the Fit lands (-8, -21) mm off early, (-3, -11) mm at the end. Fix proposed as a config gravity vector, waiting on the owner (detail below).
- 2026-11-26: Built and on main: config ball_tracking.gravity_world_xy_mmps2, default [0, 0], which is today's Fit bit for bit; switched live by a parameter on the tracker node. The Fit, its landing, the human Throw event and the Kalman fallback use it.
- 2026-11-26: Learner check: Memory rows hold the final-Fit landing, so the learned command absorbed the (-3, -11) mm bias. At the switch the true landings do not move; the recorded error jumps about +11 mm in y and the Learner walks it back in about 30 Throws (model, not flown). Keep the Memory. Ball Butler's aim correction was fitted on measured crossings and is unaffected.
- 2026-11-27: Sitting 2026-11-27, inconclusive: plumb lines not hung. Gravity vector on for 96 Columns Throws: 94 caught, landing rms 29.0 mm against 29.2 mm over 728 earlier Throws, re-aims per Catch 1.31 against 1.28. Landing error mean 6.4 mm at Throws 31 to 50, 1.6 mm at 51 to 90, inside the noise. No harm shown, no gain shown; the off arm was one Attempt of 17 Throws.
- 2026-11-27: The jugglebot Memory now holds about 95 Columns rows learned with the vector on (plant b_y moved from -5.3 to +2.3 mm); the parameter is back at its default (off) at the next launch. Owner decision: make [43.0, 83.0] the default, or leave it off and let the Memory re-learn.
- 2026-11-27: Owner decision 2026-11-27: keep the vector. [43.0, 83.0] is now the config default (logbook 2026-11-27-gravity-vector-default-on); the owner saw clearly smoother Catches with it on, which the debrief's numbers could neither confirm nor deny. The Sitting section is rewritten: plumb lines first, then two equal arms of 40 Throws, on then off.
- 2026-11-29: Owner built and installed a Mocap plumb line (bracket with three markers, string, weighted tip marker) in view of the cameras.
- 2026-11-29: Plumb line finder, launch-time accept process and offline bag tool built (logbook 2026-11-29-plumb-line-gravity-vector); tested on synthetic data only, not run on real data or the Jetson gate. Sitting section rewritten around it.
- 2026-11-30: Sitting 2026-11-29 23:35 (107 s, line still): ball_tracker_node died at start-up on the plumb parameter (fixed, logbook 2026-11-29-plumb-line-first-real-data) and the finder never matched the bracket, whose M3 marker is 2.65 mm from the CAD in plane.
- 2026-11-30: Template now follows the bracket as built, M1 and M2 trusted (owner; logbook 2026-11-30-plumb-line-as-built-template): the same bag reads (13.3, 19.0) mm/s^2 in 32051 of 32051 frames, PENDING, 7.2 mrad from (43.0, 83.0). Owner: QTM was recalibrated in the last few days, so the old pass line is void; Sitting section rewritten. GUI Plumb Line layer added.
- 2026-11-30: Passed at the Sitting of 2026-11-30 (owner flipped a marginal fail to pass): plumb vector (8.2, 17.8) mm/s^2 accepted and applied, 0.53 mrad from the 2026-11-29 reference. Vector on 79 of 81 Catches, off 44 of 49; re-aims per Catch 1.04 on, 0.98 off. Launch-to-launch reads vary from (6.8, 17.1) to (11.1, 17.6).
- 2026-11-30: The config default is still (43.0, 83.0) until a launch loads the accepted record.
