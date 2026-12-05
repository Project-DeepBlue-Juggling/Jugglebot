# Standalone prototype and how to test it

Written 2026-12-05. A bench prototype that does not mount on the robot, tested against a spare
real Cup on the same rig. Tags: [measured], [simulated], [assumed].

## What to print

Everything is already in `cad/out/` (built 2026-12-03, never printed, so expect a fit-up round).
This box cannot rebuild CAD (no CadQuery for it); geometry changes have to be run on the Windows
machine with `cad/build.py`.

| Qty | File | Material | Notes |
|---|---|---|---|
| 1 | `cup.stl` | ASA | 35 cm^3. The cone is cut down to rim r 38 so the flaps stand at the rim. The boss underneath is a plain 30 mm x 10 mm cylinder: it cannot go on the robot |
| 3 | `petal_rocker.stl` | ASA | 6.3 cm^3 each. Flap is 1.6 mm thick; print it flat on the flap's back face [assumed best, unchecked] |
| 6 | `hinge_strap_tpu.stl` | TPU 95A | 0.5 mm web. Print a few spares |
| 1 | a spare of the real Hand's Cup (`cad/real_hand/Hand.step`) | ASA | the baseline on the same rig |

Bought: 6 silicone O-rings 12.5 x 1.0 (70A), 3 dowel pins 6 x 6 mm, 3 M3 x 6 grub screws, 1 mm TPU
sheet for the open-stop pads. Stand: a 30 mm hole in a piece of ply, boss glued or wedged in, ply
clamped to the bench with the cup axis vertical. Mount the spare real Cup at the same height.

Set the latch to 2 degrees past centre to start (README, Release).

## The rig: a tilted tube

On the robot the ball enters the Cup closing at 2.75 m/s and moving sideways at 0.68 m/s (medians of
4,197 self Throws [measured]). A tube tilted 14 degrees from vertical gives both at once.

- 90 mm PVC pipe, about 0.5 m long, clamped 14 degrees from vertical. The ball slides on the low
  side, so it leaves from the same place every time.
- Release the ball from rest 0.45 m up the tube from its lower end [assumed tube friction 0.25, the
  value you measured on ASA]. Lower end about 30 mm above the flap tips.
- Check the exit speed once with the phone at 240 fps: target 2.8 m/s along the tube. Move the
  release point until it is.
- Offsets: slide the stand on a ruled line. The offset is where the ball's straight path would
  cross the seat height, relative to the cup axis. "Far" is in the direction the ball is travelling
  sideways, "near" is against it, "cross" is at right angles.
- Feeds, optional: 12 degrees, release 0.95 m up (4.1 m/s).

Film every drop from the side at 240 fps. Per drop record four things: did the ball stay in the
hand; was it on the seat within 0.25 s; how many petals shut; was it held off the seat by a petal.

## Sequence

1. **Static checks** on the assembled prototype: `BENCH_TEST.md` Part B, B1 to B9. These fix the
   toggle numbers before anything is dropped.
2. **Spare real Cup on the rig**, 20 drops at each of: centre; far 10, 20, 30; near 10, 20, 30;
   cross 10, 20, 30.
3. **Prototype with the petals taped open** (a fixed funnel), same cells.
4. **Prototype with live petals**, same cells.
5. **Cycle life** (B11), then repeat the centre and far-20 cells.

Step 2 is the important one and it is not about the prototype. A stationary hand is not the robot:
on the robot the Hand is dropping away from the ball and then braking, and the model says that
matters a great deal. So the rig cannot be read as "the robot's catch rate". It is a test of the
MODEL. What the model predicts for a stationary hand [simulated, `data/rig_M1.txt`, 20 drops a
cell, so each number is good to about +/-0.1]:

| Offset | Real Cup: seated by 0.24 s | Flaps taped open | Live petals |
|---|---|---|---|
| centre | 1.00 | 1.00 | 1.00 |
| far 10 | 1.00 | 1.00 | 0.95 |
| far 20 | 1.00 | 0.70 | 0.40 |
| far 30 | 0.80 | 0.50 | 0.60 |
| near 10 | 1.00 | 1.00 | 0.90 |
| near 20 | 0.30 | 0.05 | 0.60 |
| near 30 | 0.35 | 0.15 | 0.55 |
| cross 10 | 0.80 | 0.70 | 0.90 |
| cross 20 | 0.00 | 0.25 | 0.25 |
| cross 30 | 0.00 | 0.05 | 0.30 |

If your spare Cup on the rig looks like the first column (near-perfect on the far side, poor on
the near side and across), the contact model is right for a sand-filled ball and its robot
prediction below can be believed. If it does not, the rig numbers themselves become the evidence
and I refit to them.

## What the model now predicts on the robot [simulated]

With your measured friction (0.25) and rebound (restitution 0.26), nothing fitted, on 2,399
measured Landings (`data/cmp_M1_measured.txt`):

| Entry offset | n | Real Cup [measured] | Model: bare cup | Flaps fixed open | Live petals |
|---|---|---|---|---|---|
| 0-10 mm | 533 | 98 % | 99 | 99 | 99 |
| 10-15 | 464 | 95 % | 97 | 95 | 94 |
| 15-20 | 508 | 86 % | 89 | 78 | 77 |
| 20-25 | 405 | 56 % | 59 | 51 | 77 |
| 25-30 | 250 | 53 % | 24 | 46 | 65 |
| 30-40 | 190 | 42 % | 17 | 37 | 58 |
| all | 2,399 | 77 % | 74 | 73 | 82 |

- The bare-cup model now tracks the real Cup out to 25 mm without tuning. Beyond 25 mm it is still
  too pessimistic.
- Live petals: 82 % seated on time against 74 % for the modelled bare cup and 77 % for the real one.
  The gain is all beyond 20 mm. Flaps fixed open give nothing overall, so in this model the
  closing action is what helps, which is your intuition.
- The ball LEAVES the hand in 11.5 % of Landings with the bare cup and 2.9 % with petals. Most
  petal "misses" are balls still in the hand but not yet on the seat at 0.24 s.
- The cost: between 10 and 20 mm the petals are WORSE than the bare cup (77 % against 89 % at
  15-20 mm). These are balls kept in the hand but slow to settle. That is where half of all
  Landings arrive, so it is the thing to watch on the bench.

## What would justify going to the robot

- Step 2 matches the model's first column in shape.
- Live petals keep at least as many balls as the spare Cup in every cell and clearly more at
  near 20/30 and cross 20/30.
- At centre and 10 mm: all three petals shut and the ball is on the seat within 0.25 s in at least
  19 of 20 drops, with no ball held off the seat by a petal.
- Reopening force at 2 degrees is 1 gf or less at the flap tip (B6), and still is after 5,000 cycles.

Only the robot can test the release itself (the Hand braking away from the ball). The model says a
2 degree latch does not touch the ball; the bench can confirm the reopening force but not that.
