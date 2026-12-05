# Bench session: measurements that settle what simulation can't

Written 2026-12-05. Two parts. Part A needed no printing and has been answered; Part B is the
static half of the prototype test in `PROTOTYPE.md`. Every measurement names the `design/params.py` field or the sim
contact value it replaces. Values in the "model says" column are [simulated] or [hand calculation].

## Part A. No printing: ANSWERED 2026-12-05

Sand-filled Norwik ball; rebound 20 mm average (40 max) from 300 mm; slides at 14 degrees and does not
roll; Cup geometry from `cad/real_hand/Hand.step`; misses mostly roll round the rim and leave. See README.
The table is kept for the record.

| # | Measure | How | Replaces | Model used when asked |
|---|---|---|---|---|
| A1 | What the ball is | Make, shell or filled, any give when squeezed | explains A2-A4 | rigid sphere, R 37, 71 g |
| A2 | Ball rebound on the real Cup | Hand at rest, launch off. Drop the ball from 300 mm above the seat, on axis, phone at 240 fps from the side. Rebound height of the ball's bottom, 5 drops. Repeat onto a concrete floor | `e_cup` (e = sqrt(h_rebound / h_drop)) | 0.05, fitted to 3,300 Landings (a rebound of ~1 mm from 300 mm) |
| A3 | Ball-on-ASA sliding friction | Tape three balls into a triangle so they cannot roll, set them on a flat printed ASA plate, tilt until they slide. mu = tan(angle). 3 tries | `mu_cup`, `mu_rocker` | 0.8 fitted (0.35 was the old guess). The catch result swings hard between 0.7 and 0.9 |
| A4 | Rolling resistance | One ball on the same flat plate, tilt slowly until it starts to roll and keeps rolling. Angle in degrees | `roll_cup` (= R tan(angle), metres) | 0.02 m, which is a 28 degree slope. A hard sphere would roll at under 1 degree. If the real ball rolls at a few degrees, the fitted value is standing in for something else (ball deformation, cup geometry) and the catch model needs a different mechanism |
| A5 | Real Cup geometry | Callipers: rim inner diameter, cone depth from rim to seat ring, any lip or flare above the cone. Or export the Hand assembly from Onshape as STEP, which also gives the mount interface, the top end stop clearance and the ball sensor position for the CAD-fit item | `cup_rim_r`, `seat_polar_deg`, cup wall height in `sim/model.py` | rim r 42.5 (unverified), 55 degree cone (logbook 2026-10-19), no lip |
| A6 | Where the real misses go | One ordinary columns Sitting with the phone at 240 fps on the Hand. For 10 misses: does the ball bounce out over the rim, roll around the rim and leave, or get knocked by the rim on the way in? | which failure the flaps must fix | sim: at 20-40 mm entry the ball rides the cone wall and is carried out sideways |

A5 and A6 matter most. With the answers in, the bare-cup model reproduces the real Cup inside 25 mm of
entry offset and is too pessimistic beyond (see README).

## Part B. One petal on a printed cup (print about 4 hours, bench about 1 hour)

No new CAD is needed: print `cad/out/cup.stl` (ASA), one `petal_rocker.stl` (ASA) and two
`hinge_strap_tpu.stl` (TPU 95A), fit one petal station. Clamp the cup by its boss, axis vertical.
This box cannot run CadQuery (no aarch64 build), so a smaller dedicated block would have to be
built on the Windows machine with `cad/build.py`; one station of the real cup is the better test
anyway because it is the real geometry.

Forces are small. Use thread and paper clips or M3 nuts as weights (weigh them), or a 0.01 g scale
pushed against through a pin.

| # | Measure | How | Maps to | Model says |
|---|---|---|---|---|
| B1 | Rocker mass and balance | Weigh the rocker with its pin. With no O-rings fitted, hinge axis horizontal, note the angle the flap hangs at | `m_rocker`, `com_open` | 8.12 g; hangs within about 1 degree of the open angle |
| B2 | O-ring rate | Hang 100 g then 200 g from one O-ring, measure its stretched length each time | `band_k`, `band_F_open` (two rings per petal) | 0.44 N/mm each, 2.0 N per pair at the open pose |
| B3 | Strap stiffness | O-rings off, hinge axis VERTICAL (gravity out of it). Thread from the flap tip over a smooth pin to a weight; weight needed to hold the flap 15 and 30 degrees from its free angle | `hinge_K` | 1.0 mN.m/rad: about 1 gf at the tip (53 mm) for 30 degrees. This is the least certain number in the design |
| B4 | Open hold | O-rings on, hinge axis vertical. Force at the flap tip that just lifts it off the open stop | `tau_open` | 2.97 mN.m: 5.7 gf at the tip |
| B5 | Dead centre | Close the flap slowly by the tip and note the angle (from closed) where it snaps over | `q_dc_deg`, checks `a_len`, `b_len`, `a_dir_deg` | 4.5 degrees before closed at the 4 degree setting |
| B6 | Closed hold, no gravity | Hinge axis vertical, ball seated. Weight on a thread at the flap tip that just reopens it. At grub settings of about 2 and 4 degrees past centre | `tau_closed`, `past_dc_deg` | 0.63 mN.m at 4 degrees: 1.2 gf at the tip. About half that at 2 degrees |
| B7 | Closed hold, 1 g | Axis vertical (cup upright), same test | `tau_hold_1g` | 1.14 mN.m: 2.2 gf |
| B8 | Trigger force | Push the paddle nub straight down with a pin on the scale, flap starting open. Peak reading | `F_trigger_max` | 0.285 N (29 gf) per petal; the peak for all three together is 0.41 of the ball weight, so the ball must close them by weight alone |
| B9 | Static trigger check | Lower a ball in by hand, on axis and 10 mm off axis towards and away from the petal. Does the petal shut? Does the ball end on the seat or held off it by the shut petal? | the jam failure the replay shows (README) | on axis: shuts and seats |
| B10 | Drop test | Drop the ball from 400 mm (2.8 m/s, the real closing speed) on axis and 10, 20 mm off axis, 10 drops each, phone at 240 fps. Count: petal shut, ball seated within 0.25 s, ball bounced out | the contact model with flaps | with one petal there is no simulated number; this is a look at whether the flap slaps the ball or guides it |
| B11 | Cycle life | Flick the petal shut and open 500 times, then 5,000 (a geared motor with a cam, or by hand in front of a film). Repeat B4, B5, B6 at each stage. Note any whitening of the strap or creep of the O-rings | drift of `tau_open`, `tau_closed` | no model. The PLA cup broke at about 2,500 Throws, so 5,000 is the minimum worth knowing |

What I would change from your numbers: B2-B4 rescale the toggle (`band_k`, `band_F_open`,
`hinge_K`); B5-B7 fix the latch setting to use; B8-B9 say whether the trigger margin is real; then
the tolerance study is rerun with measured spreads in place of the assumed ones.
