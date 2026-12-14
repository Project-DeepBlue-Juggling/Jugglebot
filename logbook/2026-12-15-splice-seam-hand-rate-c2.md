---
title: "A Splice's seam Hand rate is C2 against the Knots either side of it (BUG-223)"
type: bugfix
date: 2026-12-15
status: complete
phase: "Night Shift 2026-12-15"
related_issues: [BUG-223]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/unified_cycle.py
  - tests/motion/test_splice_seam_hand_rate.py
  - logbook/2026-12-15-splice-seam-hand-rate-c2.md
---

**What.** `unified_cycle._seam_velocity` re-derives the seam Knot's rate of a truncated-head Splice from a 3-Knot `decompose` window. Since BUG-146 a tilted series' interior Hand rates are a clamped cubic spline, which that window (ends pinned to one-sided differences) misses. On a level REST spliced at every Knot of an aimed THROW (Apex 1.5 m, 7 / 9 / 11 deg, pose planner, PWAY-11 P4 Sitting limits; `/tmp/probe_bug223b.py`, uncommitted) the miss was up to 0.0098 rev/s, a seam Hand step of up to 3.39 rev/s^2. 7 Splices (Knots 27-28 / 27 / 27-30) were refused `HAND_LIMIT_C2` at 5.7-10.8 rev/s^2. Now `extend` passes the joined Hand Knots `k_s-1, k_s, k_s+1` (head's `k_s-1`, segment's knot 1) and the seam Hand rate is the 3-Knot clamped spline with its ends pinned to the rates those neighbours carry. That is exactly the rate at which `validate_cycle` Pass 5's Hermite acceleration is continuous at `k_s`. The pose channels are unchanged, bit for bit. The window's rate is still used for a joined series with no tilt at any Knot (bit-identical; a locally level seam in a series tilted elsewhere takes the spline rate), a saturated seam Knot, a declared release step (C-HAND-5) and a pure `extend` (no re-derivation).

**Why not the whole-series spline (the brief's suggestion).** The neighbours do not carry it: `k_s-1` keeps the original head's spline rate and `k_s+1` the segment's own. With the whole-series value the gate still reads 1.50 / 2.47 / 2.42 rev/s^2 at `k_s`, and the peak over `[k_s-1, k_s+1]` is 2.16 / 3.59 / 3.11 rev/s^2. With the rule above it is < 1.5e-11 at `k_s` and 1.79 / 2.97 / 2.51 over the three Knots. Both accept the same 7 Splices. The rule is O(1): no wider `decompose`.

**Control check (40 Hz).** Knot `k_s` is `WIRE_READ_KNOTS` ahead of the emitter (`SPLICE_TOO_LATE` otherwise), so only rates the wire has not read move. Position at `k_s` is pinned (`_seam_check`). Only `hand_vel_rps[k_s]` changes, by <= 0.01 rev/s in the sweep. The emitter's Hermite on `[k_s-1, k_s]` and `[k_s, k_s+1]` keeps both end positions. Its end slope at `k_s` moves to the spline's, which removes the acceleration step at `k_s` and moves 2/h x the rate change onto `k_s +- 1`. Both are inside the re-gated range (I-PLAN-10 starts it at `k_s-2`), and their peak fell on every Throw. A pure extend and a rest seam take no `hand_nbrs`, so they are unchanged. I-PLAN-11's hand baseline (<= 0.0041 rev/s, hop seed match) was not re-measured, and `INVARIANTS.md` is untouched. Open follow-up: the new seam rate moves up to 0.0098 rev/s from the window's value in a tilt slew, so that baseline's wording is unverified for tilted Splices; a day Session re-measures it and amends I-PLAN-11 if needed. The new test file covers 6 of the 7 refused Splices (11 deg Knots 28 and 29 are swept, not pinned) and the all-level exemption only; the saturated-Knot and release-step exemptions have no dedicated test.

**Verification.** New tests confirmed failing on main: 5 splices refused `HAND_LIMIT_C2`, 7 deg Knot 29 seam step 3.387, and a `TypeError` for the new keyword. They pass with the fix.
- 2026-12-15, `night_shift_nonet.sh flock /tmp/jugglebot-tests.lock python -m pytest tests/motion/test_splice_seam_hand_rate.py tests/motion/test_splice_tilt_rate_seam.py tests/motion/test_unified_cycle_splice.py tests/motion/test_hand_drop_rate_c2.py tests/motion/test_seed_rest_knot0_rate.py -q -p no:cacheprovider`: **74 passed in 4.25 s**.
- 2026-12-15, the same wrapper + flock, `python -m pytest` over all 36 other test files that call `splice_at` / `install_segment` / `head_truncated` (`grep -rl` over `tests/` and `sim/`, `tests/hardware` excluded) `-m "not serial" -n 4 --dist loadfile`: **2182 passed in 368.62 s**.
- 2026-12-15, same wrapper + flock, `python -m pytest tests/motion/test_unified_cycle_budget.py tests/motion/test_validate_cycle_budget.py -q -p no:cacheprovider`: **5 passed in 6.24 s**.
