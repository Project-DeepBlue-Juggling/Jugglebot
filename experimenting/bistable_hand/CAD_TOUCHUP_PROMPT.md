I'm Harrison. I build Jugglebot, a juggling robot. This folder, `experimenting/bistable_hand/` in the Jugglebot repo, is a design study for a passive catching hand: three rigid rockers ("petals") around the cup, each a flap above a TPU strap hinge plus a trigger paddle under the ball, held open or shut by an over-centre toggle made of two silicone O-rings per petal. I have decided to build a standalone bench prototype (it does not mount on the robot) and test it before deciding anything about the robot. Your job is to get the CAD ready to print on an FDM printer. You are on my Windows 10 machine, which is the only one that can run the CAD: the Jetson where the analysis was done has no CadQuery build.

## Read first

1. `README.md`, top section ("Update 2026-12-05 evening"). The older sections below it are kept for the record and partly withdrawn.
2. `PROTOTYPE.md`: what gets printed and how it will be tested.
3. `design/params.py`: the single source of truth for every dimension. Then `design/planar.py` and `cad/build.py`.
4. `BENCH_TEST.md` Part B: the measurements I will take on the printed parts. The parts have to make those measurements possible.

`report/index.html` is the original write-up from before any real data and is superseded.

## Confirm the environment before changing anything

- `python design/planar.py` must print `tau_open` -2.967, `tau_closed` 0.634, `F_trigger_max_over_mg` 0.41.
- `python cad/build.py` must give an 8.12 g rocker and a 37.9 g cup with zero interference, and rewrite `cad/out/`.
- It was built with Python 3.13, cadquery 2.8.0, mujoco 4.1.0. If the folder has no working `.venv`, make one: `pip install cadquery mujoco numpy scipy matplotlib`.

If these do not reproduce, stop and tell me before editing geometry.

## What is wrong with the CAD today

Nothing here has ever been printed. I looked at the models and found two problems; expect more.

1. **The pin the O-ring goes around intersects the petal.** There are two pegs per side: A on the cup's ear and B on the rocker (`A_pt`, `B_pt`, `PEG_D`, `RING_Y`, `EAR_Y`, `HUB_Y` in `cad/build.py`). The script's interference check passes, so it is not checking what I am seeing. Find out which peg and which pose, and ask me for a screenshot if you cannot reproduce it. Then make the check honest: sweep the rocker through its whole stroke (closed to open, at least every 2 degrees) and test rocker against cup, pegs and the O-ring's actual path at each angle, for all three petals. The O-ring needs room to be fitted by hand and must not rub on anything as it swings.
2. **The rocker is not FDM-friendly**, and I am not sure it can be made so in one piece. It is a 1.6 mm flap with ribs, a hub with strap sockets, two pegs and a paddle arm, all at different angles. Work out an orientation and, if needed, a redesign. Options I would consider reasonable: print flat on the flap's back face and redesign the hub features to suit; split it into two or three pieces that screw or key together; replace printed pegs with steel pins or M2 screws (a printed peg loaded in shear across its layers will snap). Tell me the trade-offs and what you recommend before doing anything large.

Also check, and fix what needs fixing:

- The cup: orientation, overhangs under the hinge lands, ears and troughs, whether the strap beads can actually be slid into their sockets, whether a hex key can reach the M3 grub screws once assembled.
- The TPU strap: a 0.5 mm web with beaded ends. Say how to print it (orientation, perimeters) and whether the web should be thicker for a first build, and what that does to `hinge_K`.
- Clearances for printed parts: sockets, pin bores, the 0.4 mm flap-to-ball gap, the 0.3 mm paddle gap. State the tolerance you assumed.
- Anything that needs supports in a place where supports cannot be removed.

## What must not drift

The design reconciles "traps the ball" with "the lightest touch releases it", and the numbers that do it are few and sensitive. Treat these as fixed unless you flag the change and its consequences to me first:

- The toggle geometry: `P`, `a_len`, `b_len`, `a_dir_deg`, `past_dc_deg`, `band_k`, `band_F_open`. If a peg has to move to clear the petal, rerun `planar.py` and report the new `tau_open`, `tau_closed`, `q_dc_deg`, `F_trigger_max_over_mg`, and say whether the O-ring size still fits.
- The seat: ball radius 37 mm, seat ring 55 degrees from the ball's bottom pole. This was verified against the real Hand (`cad/real_hand/`): rim inner radius 42.65 mm, cone 34.85 degrees from the axis.
- The rocker's balance. Its mass, centre of mass and inertia about the hinge are load-bearing for the whole concept: the simulated tolerance study found the release is sensitive to centre-of-mass shifts of 0.5 mm. Today: 8.12 g, `com_open` (-0.27, 11.9) mm from the pivot, 5.42e-6 kg m^2. After ANY rocker change, rerun `cad/build.py` and copy `m_total_g`, `com_open` and `I_hinge_kgm2` from `cad/out/mass_props.json` into `design/params.py`. If a redesign moves the centre of mass, restore it (the steel dowel in the paddle is the trim weight) or tell me what it costs.
- The closed latch is set by the grub screw and will start at 2 degrees past centre, not the 4 in `params.py`. Make sure the screw's travel covers 1 to 5 degrees.

After geometry changes, rerun what can run on this machine: `planar.py`, a small `sim/catch_mc.py` (variant names are separated by `;`, not commas), and `sim/throw_real.py`. The measured-Landing replay (`sim/replay.py`, `sim/tolerance.py`, `sim/rig.py` and everything in `calib/`) needs data that lives only on the Jetson; do not try to run it. I will rerun it there from your updated `params.py`.

## Extra parts for the bench

- A stand. The cup's boss is a plain 30 mm x 10 mm cylinder. Either a printed stand that clamps it, or change the boss to a flat screw-down base. It must hold the cup axis vertical and survive a ball arriving at 4 m/s.
- A way to hold all three petals open for the "fixed funnel" test (a clip or a pin through the ear), removable without disturbing the latch setting.
- A baseline cup. `cad/real_hand/Hand.step` is the real Hand exported from Onshape (one solid, cup axis along +Y, seated ball centre at about (0, 43.5, 63.4) mm, rim plane at y = 40). Make a printable cup-only part from it with the same base as the prototype, so both sit at the same height on the same stand.
- Optional: a bracket that holds a 90 mm PVC pipe at 14 degrees from vertical over the stand, with the offsets in `PROTOTYPE.md` marked.

## What I want back

1. The corrected `cad/build.py` and `design/params.py`, with the stroke-sweep interference check passing.
2. Print-ready STLs in `cad/out/`, each already in its print orientation, plus STEP.
3. `PRINTING.md`: per part the material, orientation, layer height, perimeters, infill, supports, and the order of assembly. A bill of materials with exact O-ring, pin and screw sizes.
4. A short list of what changed and what each change did to the statics and the mass properties, with [calculated], [simulated] and [assumed] marked.
5. `README.md` brought up to date.

## How to work

- Check in with me before a redesign that splits the rocker or moves the toggle geometry. Small fixes, just do.
- `prism()` in `cad/build.py` asserts solid validity on purpose: self-intersecting polygons previously produced invalid solids that silently dropped features from boolean unions. Do not remove the assert.
- CadQuery's hidden-line SVG export comes out rotated 180 degrees for the view used; `report/figs_cad.py` patches it.
- I can print and measure. If a test coupon would settle a fit (a bead socket, a pin bore, a strap), design the coupon and ask me to print it before the full set.
- This folder is inside the Jugglebot repo. Follow the repo's `CLAUDE.md` when committing (logbook entry, `Logbook-Entry:` trailer). Do not touch anything outside `experimenting/bistable_hand/` without asking.
