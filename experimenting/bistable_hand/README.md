# Bistable-petal hand for Jugglebot

A passive catching hand: three spring-loaded petals stand open as a funnel while the hand is
empty, the landing ball trips them shut around itself, and they swing clear again at release.
No actuators, no wiring beyond the existing ball-present switch.

Everything here is a design study: statics, a contact simulation and a parametric CAD model.
Nothing has been printed or tested on the robot.

## Update 2026-12-05 evening: owner measurements, prototype decision

Supersedes the section below where they disagree.

- **Decision (owner):** build a standalone bench prototype, not a robot part. Plan: `PROTOTYPE.md`.
- **Ball [measured by owner]:** Norwik, soft plastic shell filled with sand. Slides on ASA at 14 degrees
  (friction 0.25) and slides before it rolls. Rebound from 300 mm averages 20 mm, 40 mm at most, at
  odd angles (restitution about 0.26, variable). Misses are mostly balls rolling round the rim and leaving.
- **Real Cup geometry [measured from `cad/real_hand/Hand.step`, `cad/real_hand/`]:** rim inner radius 42.65 mm,
  cone 34.85 degrees from the axis (contact ring 55.15 degrees from the bottom pole), spherical bowl
  R 35 below the cone. The seated ball's centre is 3.5 mm ABOVE the rim plane. The model's cup was right
  (`params.py` keeps `cup_rim_r` 42.5; the 0.15 mm difference was left so results stay comparable).
- **Contact model:** friction 0.25, restitution 0.26, rolling coefficient 0.01 (the ball does not roll).
  With these measured values and no fitting the bare cup matches the real Cup out to 25 mm of entry
  offset. The fitted set below (0.8 / 0.05 / 0.02) is WITHDRAWN: it had the friction wrong by a factor of 3.
- **Comparison on 2,399 measured Landings [simulated]:** real Cup 77 %, modelled bare cup 74 %, flaps
  fixed open 73 %, live petals 82 %. The ball leaves the hand in 11.5 % (bare) against 2.9 % (petals).
  Petals are worse than the bare cup at 10-20 mm (slow to settle). Table in `PROTOTYPE.md`.
- The tolerance study and the latch-depth result below were run with the withdrawn contact set and
  have not been rerun; the release result does not depend on cup friction, the catch spread might.

## Earlier status (2026-12-05 morning), kept for the record

Written before the owner's measurements. WITHDRAWN in this section: the recommendation, the fitted
contact set and every statement that depends on it ("matches only inside 20 mm", the four-row table),
and "what would change the recommendation". Part A of `BENCH_TEST.md` has since been answered. The
measured Cup table, the release measurements and the method still stand.

`report/index.html` is the ORIGINAL write-up and is superseded wherever it disagrees with this
section. Tags: [measured] from rosbags or the Hand capture, [simulated], [assumed]. Nothing printed.

### Recommendation at that point (superseded: the owner chose a standalone bench prototype)

The measured data removes most of the case for it, and the calibrated model cannot support the rest.
Do Part A of `BENCH_TEST.md` first (no printing). What would change this is listed at the end.

### What the real Cup does [measured]

4,661 Landings on the Hand from 28 bags (2026-11-18 to 12-02), each with the ball's entry point
measured relative to the Cup (Mocap ball marker against a per-bag seat-line calibration, about 2 mm
rms) and "caught" taken from the raw Hand ball sensor 0.16-0.25 s after entry. `data/real_stats.txt`.

| Entry offset from Cup axis | n | Caught |
|---|---|---|
| 0-10 mm | 959 | 98 % |
| 10-15 mm | 929 | 96 % |
| 15-20 mm | 1,022 | 84 % |
| 20-25 mm | 823 | 59 % |
| 25-30 mm | 460 | 51 % |
| 30-40 mm | 362 | 41 % |
| 40-50 mm | 90 | 29 % |

- Overall 77 % (self Throws 79 %, n 4,197; Feeds 54 %, n 464). Entry offset p50 17 mm, p90 30, p95 35.
- At entry the ball closes at 2.4-3.0 m/s (Feeds 3.7-4.3) and moves SIDEWAYS relative to the Cup at a
  median 0.68 m/s (p90 1.0), because the Platform is still translating. Misses grow in the direction
  of that motion (a ball entering 15-25 mm on the far side is caught 79 %, on the near side 88 %).
- The ball is very dead: median rebound 3.5-6 mm for entries inside 15 mm.
- The sensor reads seated a median 83-120 ms after entry even with no rebound, so seat time is
  sensor latency and cannot calibrate restitution.

### Contradictions of the earlier report and of the 2026-12-04 status

1. "e = 0.3 is the supported value" is WRONG. With the old contact model the bare cup at e = 0.05
   still caught only 34 % of Landings the real Cup caught 81 % of. Restitution near zero, sliding
   friction about 0.8 (was 0.35) and a large rolling resistance (0.02 m) are what the data wants.
2. "No cup-relative catch data exists" is WRONG; it is in the bags and is now extracted.
3. The headline 73 -> 89 -> 96 % does not survive. On the measured Landings [simulated]:

   | Contact set (cone mu / roll / flap mu) | n | Real Cup | Sim bare cup | Fixed flaps | 3 petals |
   |---|---|---|---|---|---|
   | 0.8 / 0.02 / 0.8 (best fit inside 20 mm) | 3,319 | 78.1 | 70.8 | 83.5 | 81.8 |
   | 0.8 / 0.02 / 0.3 | 1,155 | 77.8 | 70.9 | 80.5 | 81.6 |
   | 0.7 / 0.012 / 0.7 | 1,146 | 78.9 | 87.3 | 77.8 | 89.4 |
   | 0.9 / 0.012 / 0.9 | 1,146 | 78.9 | 69.8 | 73.2 | 81.8 |

   Against the REAL Cup's rate the petals come out +3 to +10 points, not +23, and the answer to
   "do bistable petals beat flaps fixed open" changes sign with friction (-1.7 to +11.5 points).
4. The model is still not calibrated beyond 20 mm. No contact set reproduces the real curve: the
   best fit gives the bare cup 43 / 23 / 16 % at 20-25 / 25-30 / 30-40 mm where the real Cup gets
   61 / 57 / 45 %, and moving friction from 0.8 to 0.7 flips it to 89 / 81 %. Everything the flaps
   are supposed to add happens in exactly that range. The fitted rolling resistance equals a 28
   degree slope, which no hard ball has, so it is standing in for something the model lacks (ball
   deformation or real Cup geometry). Treat the table above as "unresolved", not as a small win.
5. "Repeatable to +/-3 mm/s" at release holds for one nominal hand only. Across printed-part
   tolerances a 4 degree latch touches the ball in 73-87 % of builds at Apex 0.5 m and takes
   21-29 mm/s off the launch with 18 mm/s spread between builds (`data/tol_latch4.txt`).
6. New failure the old study did not report: in 6-7 % of replayed Landings a petal shuts and the
   ball is in the hand but not on the seat 0.24 s after entry (`data/tol_latch*.txt`).
7. "Trap the ball in a known position to make the Throw precise" has no measured support: the
   repo's E1 (logbook 2026-11-27) found the launch scatter arises at separation, not from where the
   ball sits, and these petals stand 0.4 mm clear of the ball, so they do not constrain it there.

### Release [measured + simulated]

- [measured, 417 Throws, 100 Hz Hand capture 2026-12-02] the Hand decelerates at a median 63-69 m/s^2
  in the first 10 ms after its velocity peak and about 74 m/s^2 in the next 10 ms. That matches the
  planned C-HAND-5 step (+42 -> -81 m/s^2 at Apex 0.95 m) with a lag of 8-10 ms at most.
- [planned] the FEAT-77 "continuous" release shape eases in instead: about -10 m/s^2 at release,
  -43 at +10 ms, -93 at +25 ms. `sim/planned_profiles_continuous.json`.
- [simulated] nominal hand, both shapes: a 2 degree latch never touches the ball at any Apex or lag;
  a 4 degree latch touches at Apex <= 0.75 m.
- **Latch depth: 2 degrees past centre, if it is built.** Tolerance study at 2 +/- 0.7 degrees
  [simulated, 30 builds]: no contact at Apex 0.95 m with either shape; at Apex 0.5 m 7 % of builds
  touch on the step shape (worst -11 mm/s) and 17 % on the continuous shape (worst -27 mm/s).
  All three petals still latch on every caught ball.

### Tolerance study [simulated, `sim/tolerance.py`]

O-ring force +/-10 % sd per petal, strap stiffness x lognormal 0.35, latch +/-0.7 degrees, centre of
mass +/-0.5 mm, mass +/-4 %, flap friction 0.5-0.9, all drawn together; 30 builds x 40 measured
Landings each, the nominal hand on the same Landings. Catch: toleranced mean equals nominal
(83.3 vs 83.4 %), build-to-build sd 2.7 points, worst build 70 %. Catch is not sensitive to these
tolerances; release is, through latch angle and rocker balance (see 5 above).

### Not done

- CAD fit to the real robot (mount, funnel ring, end stop, ball sensor): CadQuery has no build for
  this Jetson, and nobody has done it. The Onshape export it needs is now at `cad/real_hand/Hand.step`.
- Full-robot sim: not attempted; the measured-Landing replay covers real trajectories and tilt.

### What would have changed that recommendation (superseded by `PROTOTYPE.md`)

- A5/A6 showing the real misses are balls carried out over the rim sideways: then a simple FIXED
  rim extension on the far side is worth a print before any mechanism.
- A2-A4 giving contact values that let the bare-cup model match the table above out to 40 mm, with
  the petals then still ahead of fixed flaps by more than about 5 points.
- A separate reason to want the ball enclosed (tilted Throws, a faster pattern) that catching
  statistics do not capture.

## How the measured-Landing replay works

`calib/extract_landings.py` cuts a window round every announced Landing on the Hand out of a bag;
`calib/landings.py` fits the seat line and telemetry lag, then builds one record per Landing (entry
point and velocity in the Cup frame, Cup pose and Hand motion through the Catch, sensor trace);
`sim/replay.py` plays each record through the hand-frame model with the measured Platform and Hand
accelerations as gravity and judges "seated" at 0.24 s. `sim/calibrate.py` scores the bare cup
against the real outcome. `calib/yield_to_tests.sh` pauses these jobs while a test suite runs on the box.

```bash
source ~/Desktop/PDJ_venv/venv/bin/activate
cd calib && bash -c './extract_all.sh ~/Desktop/rosbags/2026-12-02_08-26-37' && ./build_recs.sh && python real_stats.py
cd ../sim && python replay.py ../data/out.json "bare cup;fixed funnel;3 petals" e_cup=0.26 mu_cup=0.25 roll_cup=0.01 mu_rocker=0.25 e_rocker=0.26 --
python tolerance.py ../data/tol.json 30 40 2 e_cup=0.26 mu_cup=0.25 roll_cup=0.01 e_rocker=0.26 --
```

`data/landings/` (440 MB of extracted windows) and the per-Landing result JSONs are NOT committed; they live in `temp/grasping_hand_design/data/` on the Jetson and can be regenerated from the bags. `sim/_repro.py` is a
throwaway and can be deleted. `e_cup` at or below 0.02 is numerically broken in `sim/model.py`; use 0.05.

## Layout

| Path | What it is |
|---|---|
| `design/params.py` | Single source of truth for every dimension, spring rate and mass property |
| `design/planar.py` | Radial-section synthesis and statics (torque/energy curves, trigger and release forces). `python3 planar.py` prints the summary |
| `sim/model.py` | MuJoCo model of cup + petals + ball in the hand frame (hand acceleration applied as gravity) |
| `sim/scenarios.py` | Catch, throw and empty-hand shake scenarios |
| `sim/catch_mc.py` | Monte Carlo catch study versus landing offset |
| `sim/throw_study.py` | Release study: braking level/jerk, petal mismatch, latch-depth sweep (synthetic profile) |
| `sim/planned_profiles.json`, `sim/real_profiles.py` | Hand knots from the production planner (Apex 0.3-1.35 m) and their acceleration replay |
| `sim/throw_real.py` | Release study on the planned stepped release, with a drive-lag sweep |
| `sim/catch_real.py` | Catch study on the planned Landing/Dwell/launch, cup-relative offsets |
| `calib/`, `sim/replay.py`, `sim/calibrate.py`, `sim/tolerance.py` | Measured-Landing extraction, replay, contact calibration and tolerance study (2026-12-05) |
| `sim/dump_planned.py` | Dumps planner Hand knots for both release shapes |
| `PROTOTYPE.md`, `sim/rig.py` | Standalone prototype plan and the model's prediction for a stationary hand on a tube rig |
| `cad/real_hand/` | Kernel-free survey of the real Hand STEP export |
| `BENCH_TEST.md` | Measurements to take, each mapped to a parameter |
| `cad/build.py` | CadQuery model; writes STEP/STL and mass properties to `cad/out/` |
| `report/figs_cad.py`, `report/figs_sim.py` | Figures used in the report (`report/fig/`) |

## Reproduce

```bash
pip install mujoco cadquery numpy scipy matplotlib
cd design && python3 planar.py                 # statics summary
cd ../cad  && python3 build.py                 # CAD + interference check + mass_props.json
cd ../sim  && python3 catch_mc.py 24 mc_final.json "bare cup;3 petals rigid;4 petals rigid;3 petals breakaway" 0.5,0.3
python3 catch_mc.py 24 mc_fixed.json "fixed funnel" 0.5,0.3
python3 throw_study.py                          # writes throw_study.json
cd ../report && python3 figs_cad.py && python3 figs_sim.py
```

After changing rocker geometry, copy `m_total_g`, `com_open` and `I_hinge_kgm2` from
`cad/out/mass_props.json` into `design/params.py` before re-running the simulations.

## Parts (per hand)

| Qty | Part | Material | File |
|---|---|---|---|
| 1 | Cup with hinge lands, ears and stops | ASA | `cad/out/cup.step` |
| 3 | Petal rocker (flap + hub + trigger paddle) | ASA | `cad/out/petal_rocker.step` |
| 6 | Hinge strap, 0.5 mm web, beaded ends | TPU 95A | `cad/out/hinge_strap_tpu.step` |
| 6 | O-ring 12.5 x 1.0 mm | silicone 70A | bought |
| 3 | Dowel pin 6 x 6 mm (paddle nub and counterweight) | steel | bought |
| 3 | M3 x 6 grub screw (closed stop, sets latch depth) | steel | bought |
| 3 | 1 mm TPU pad on the open stop | TPU | cut from sheet |

`assembly_open.step` and `assembly_closed.step` show both states. The mount boss under the cup is
a placeholder: the real interface lives in the Onshape master and has to be copied across.

## Tuning on the bench

1. **Balance.** With the ring removed the rocker should hang with the flap at its open angle
   (centre of mass above the pivot). Trim with the pin length if not.
2. **Open hold.** Fit the O-rings. The flap should sit firmly on the open stop and not move when the
   hand is shaken hard. Target 3 mN.m (about 5 gf pushing at the flap tip).
3. **Latch depth.** Seat a ball. Back the grub screw out until the petal just stays shut, then
   3/4 turn (about 1 degree) further. Fewer degrees past centre gives a lighter release but a
   latch that is easier to shake open. Start at 2 degrees (see Release); 4 touches the ball
   at low Apex in simulation.
4. **Trigger.** Lower a ball in by hand. All three petals must close under the ball's weight alone.
   If not, the O-rings are too strong or the strap is too stiff.

## Known limits

- Catch rates come from a contact model that matches the real Cup only inside 25 mm of entry offset.
  Neither the absolute numbers nor the comparison between variants is settled (see Status).
- The closed petals are a light detent, not a clamp. The cone seat locates the ball; the petals
  will not hold it against a hard rebound or a sideways shove above about 1.4 g.
- Hinge torques are a few mN.m, so O-ring and strap tolerances matter. Expect to tune each petal.
- The prototype cup, three rockers and straps total 63 g (`cad/out/mass_props.json`). The earlier
  "about 26 g more than today's Cup" was an estimate and is unverified. Re-check the throw envelope
  and end-stop clearance before anything goes on the robot.
