---
title: "Bench Hand probe: publisher-side skip and catch-up send patterns (fw54_bench_stall --pattern), run on the twin first"
type: feature
date: 2026-12-11
status: complete
phase: "stream delivery contract, emit_catch_up bench check"
related_plan: emitter-process.md
related_issues: []
files_changed:
  - tools/probes/fw54_bench_stall.py
  - tests/motion/test_fw54_bench_stall_probe.py
  - logbook/2026-12-11-bench-probe-catch-up-send-pattern.md
  - logbook/INDEX.md
---

# Bench probe: the catch-up send pattern against a skipped frame

**Why.** FEAT-79 flies the emit_catch_up rule on the robot; its only hardware-unproven part is what the real Hand, pump and forwarder do when a late frame is followed at once by its successor. No bench mode runs the emitter, but `fw54_bench_stall.py` is already the Setpoint publisher on :5557, so it can reproduce the send pattern itself. Option (b) of the scratchpad study; no production file is touched.

**What.** `--pattern {stall,skip,catchup,both}` (default `stall`: the old grid, pinned by a test). `pattern_sends` is the pure schedule: skip never sends the late frame k and the successor goes out on its own grid time (ceil(d/25 ms) Knots after k-1); catchup sends k d ms late, then per the rule as built the newest overdue grid frame at once (`--pair-gap-ms`, cells 0 and 3 ms), stamped on its own grid time, then the grid; a test pins it equal to `stall_chain_probe.emitter_schedule(catchup, pre)`. `SetpointStreamer.set_pattern` carries it on the real publisher thread (no `fault_delay`). Frame depth: pattern runs use the config depth (`JB_TRAJ_FRAME_KNOTS` / `JB_TRAJ_COMMITTED_KNOTS` = 3/3), the stall grid stays 7/4, `--depth` forces either; the run prints it and the CSV has a `depth` column (the firmware and launch pin nothing: each frame carries its own depth). Per cell: STOP_EVENTs, fault_state, max_dev_value, the Hand step at the pair from /hand_telemetry, re-arm; and whether the pair was both forwarded: `/link_status` `fwd_drops_total` delta (the newest-only drain's discards) and `fwd_seq` delta. The firmware's own receive count is not read by the probe, so "both reached the firmware" is inferred from "none coalesced". The dry-run prints the twin's prediction per cell from the same schedule code.

**Twin headline (dry-run, `--pattern both --top-stop 6.0`, 3/3, 2026-12-11).** 20 ms: clean under both rules in all three phases. 30 ms: skip STOPs, catch-up is clean at gap 0 and 3 ms. 40 and 50 ms: both STOP. Catch-up's commanded step per Knot is no larger than skip's except peak-up/40 ms/gap 0 (1.152 against 1.090 rev) and down/40 ms (1.042 against 1.001 rev), both cells where both rules STOP. No latch, no Fault in any cell.

**Verification.** Grep (2026-12-11, `grep -rln fw54_bench_stall` over tests, tools, mapkit, .claude, plans, map, logbook, ros_ws): the only code reader is `tests/motion/test_fw54_bench_stall_probe.py`; the rest are runbooks, Items, logbook and a launch-file comment. `pytest tests/motion/test_fw54_bench_stall_probe.py -q -p no:cacheprovider` (2026-12-11): 67 passed in 74.7 s. Dry-run of the stall grid unchanged: `--dry-run --grid reduced` PASS, wire check ok. Not flown.
