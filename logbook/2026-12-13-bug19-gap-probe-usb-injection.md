---
title: "BUG-19: the lead-clamp gap probe makes its encoder-frame gaps over the bench ODrive's USB (--inject usb), because can-bridge FW 52 refuses the mid-stream SDO write while Armed; analyse() now reads the hold flush from the drive (offset from the held input_pos, iq step at the freeze)"
type: feature
date: 2026-12-13
status: complete
phase: "BUG-19 bench-leg Sitting prep"
related_issues: [BUG-19, BUG-99]
files_changed:
  - tools/probes/lead_clamp_gap_bench.py
  - tools/probes/README.md
  - map/bug-motor-fb-stale-suppression-leaves-the-odrive-holding-its.md
  - logbook/2026-12-13-bug19-gap-probe-usb-injection.md
  - logbook/INDEX.md
---

# BUG-19: the gap probe injects over USB

**What.** `tools/probes/lead_clamp_gap_bench.py` gains `--inject usb`. It writes `axis0.config.can.encoder_msg_rate_ms` by name over the bench ODrive's own USB port (`odrive.find_sync`), not as an SDO write through the bridge. The existing `--inject sdo` path is unchanged and still refuses on FW 52 and later. The USB mode works as follows:

- **Before it runs**, it refuses unless the drive reads 10 ms, and it never saves the configuration (a power cycle of the drive restores 10 ms).
- **During the series**, one lock serialises every USB call, and a poll thread samples `pos_estimate`, `controller.input_pos`, `controller.input_vel` and `motor.foc.Iq_measured`.
- **In `analyse()`**, each rate-0 window gets a BUG-19 table: the suppression edge is where `input_pos` freezes, the offset is the settled position minus the held `input_pos`, and the iq step is measured at the freeze. A PASS or FAIL verdict follows from BUG-19's `pass:`.
- **`--usb-check`** connects and reads only.

The link-owner check now ignores `pytest` command lines, whose test file names contain `teensy_bridge_node`.

**Why.**
- **The SDO path is blocked.** BUG-19's bench-leg row could not fly on FW 56: FW 52 (BUG-99 D1) refuses SDO_WRITE while Armed, and the probe refused itself. The flush is still in FW 56 (`leg_interp.cpp` BUG-19 block).
- **No hardware evidence exists yet.** Before changing the probe we looked for the flush on the robot:
  - none of the launch logs since the FW 35 flash on 2026-11-01 shows a `MOTOR_FB_STALE` edge;
  - the 10 Hz `/link_status` `fault_state` in 32 bags (2026-11-01 to 11-13, plus the three 2026-11-21 bags that have no launch log) shows none either.

  A flush shows on that headline, because only a headline `MOTOR_FB_STALE` flushes (`fault_machine.cpp` precedence), so as far as the records show it has never fired on hardware.
- **USB measures the flush directly.** Reading `input_pos` and `input_vel` from the drive measures "the last transmitted command" exactly. LEG_CMD cannot: it runs at 100 Hz, is written while suppressed, and the edge falls on a 10 Hz fault-task tick.

**Audit (2026-12-13, `/audit --unstaged`, findings 1-4, 6 and 7 applied, 5 skipped).** The triangle reverses at t = 0.2 + 0.4 k s and the freeze lands 0.15-0.25 s after the gap write, so the first recipe's starts (2, 4, 6, 8 s) put every freeze on a vertex, where vel_ff is about 0 and a Leg without the flush holds too. The gaps now start at 1.75 + 2 k s (mid-ramp). A gap that freezes below 0.5 rev/s is INCONCLUSIVE. The verdict is PASS only when every rate-0 gap is measured, mid-ramp and passing, and it is INCOMPLETE otherwise. A gap passes only if held input_vel is under 0.05 rev/s and the offset is within 0.01 rev. A USB connect failure no longer prints a power-cycle warning for a drive the probe never touched.

**Verification.**
- 2026-12-13, `python tools/probes/lead_clamp_gap_bench.py --self-test`: PASS. This adds 11 BUG-19 checks:
  - a synthetic flush (offset within 0.01 rev, verdict PASS);
  - the FW 33 no-flush signature (0.04-0.06 rev, FAIL);
  - a 14 A jolt (FAIL);
  - a freeze at a vertex (INCONCLUSIVE gaps, INCOMPLETE);
  - one gap not measured (INCOMPLETE);
  - held input_vel 2 (FAIL);
  - no `usb.jsonl` (no verdict).
- 2026-12-13, `python tools/probes/lead_clamp_gap_bench.py --inject usb --dry-run --gaps 1.75:0:0.6,3.75:0:0.6,5.75:0:0.6,7.75:0:0.6`: rc 0, the four USB writes listed at 1.75, 3.75, 5.75 and 7.75 s.
- 2026-12-13, `python tools/probes/lead_clamp_gap_bench.py --inject usb --usb-check` with no drive on USB: `USB CHECK FAIL: TimeoutError()`, rc 1.
- 2026-12-13, `python tools/probes/lead_clamp_gap_bench.py --analyse ~/Desktop/Jugglebot/temp/probes/lead_clamp_gap_bench/20261027_213355_fw33`: the same table as before the change.

No hardware has run the USB path yet; the bench-leg Sitting is the first run.

**Fix at the Sitting (2026-12-13, step 3).** `--usb-check` refused the bench Leg at `encoder_msg_rate_ms = 9`. The probe had hard-coded 10 ms as nominal, but the production Leg and Hand configs have run 9 ms since 2026-11-06 (`config/ODrive config Files/odrive_pro_leg_config.json`). The USB path now takes the drive's own starting rate as nominal: it accepts 1 to 20 ms, refuses 0, and restores that rate after each gap and in the finally. The SDO path is unchanged. Verification:
- 2026-12-13, `python tools/probes/lead_clamp_gap_bench.py --inject usb --usb-check` against the bench Leg (45 V off): `= 9 ms (usable: the run restores it)`, `USB CHECK OK`, rc 0.
- `--self-test`: PASS.
- `pytest tests/motion/test_bench_fw52_armed_gate.py tests/sim/test_sitting_sections.py tests/sim/test_mapkit_sheet.py tests/sim/test_no_legacy_item_ids.py`: 121 passed.
