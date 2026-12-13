---
title: "Bench-leg Sitting 2026-12-13 debrief: BUG-19 passes on FW 56; the can-bridge suppress-edge hold flush leaves the Leg within 0.0032 rev of the last transmitted command (FW 33: 0.05 rev), with an iq step of 5.0-5.9 A and no jolt; BUG-19 closes, and its three Hand instances move to BUG-226"
type: investigation
date: 2026-12-13
status: complete
phase: "Sitting debrief"
related_issues: [BUG-19, BUG-226]
files_changed:
  - logbook/2026-12-13-sitting-debrief-3.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - map/sheets/2026-12-13-bench-leg.results.yaml
  - map/bug-motor-fb-stale-suppression-leaves-the-odrive-holding-its.md
  - map/bug-three-hand-odrive-state-divergences-carried-over-from-bug-19.md
  - tests/sim/no_legacy_item_ids.tsv
---

# Bench-leg Sitting 2026-12-13 debrief

## Summary

Sheet `2026-12-13-bench-leg` had 6 steps and no launch. All 6 were flown (the operator's notes for steps 1-4 and 6 read "done", and step 5 carries the run's console output). The bench Leg (node 0, ODrive fw 0.6.11) sat alone on CAN2 of the can-bridge on FW 56 / PROTOCOL 15. Its encoder-frame gaps were written over the drive's own USB (`--inject usb`, logbook 2026-12-13-bug19-gap-probe-usb-injection).

| Item | step | criterion | measured | verdict |
|---|---|---|---|---|
| BUG-19 | 5 | Leg within 0.01 rev of the held input_pos with held input_vel 0, MOTOR_FB_STALE self-clears, no MAX_DEVIATION, iq step under about 10 A, no visible jolt | Run `temp/probes/lead_clamp_gap_bench/20261213_162004_fw56`, 4 of 4 gaps mid-ramp (last vel_ff ±2.00 rev/s). Held input_vel 0.00. Offset -0.0029 / -0.0002 / -0.0032 / -0.0004 rev, at most 0.23 mm. iq step 5.2 / 5.0 / 5.8 / 5.9 A. The stale cleared 0.09 s after each restore. Fault states seen were only NONE and MOTOR_FB_STALE. The drive rate went back to its own 9 ms. No jolt (owner). | **pass** (derived, owner confirmed) |

- **Merged:** nothing; BUG-19 had no held branch (FW 35's flush has been on `main` and on the board since 2026-11-01). BUG-19 is closed as `complete`.
- **Held:** nothing.
- **Filed:** BUG-226, low. The three other Hand ODrive-state divergences folded into BUG-19 by the 2026-10-28 survey were not part of this Sitting: the wrong input mode, the Guard measuring against the raw plan, and RETARGET's 0x011/0x00C arbitration order. None is checked against FW 56 yet.
- **Rebuild:** none (no `ros_ws/` change).
- **Records and Memory:** `tools/runtime_records.py status` showed every file in step, because no launch ran.

**Fixed during the Sitting.** Step 3's `--usb-check` refused the drive's 9 ms encoder rate, because the probe had hard-coded 10 ms. The production Leg config has run 9 ms since 2026-11-06. The probe now uses the drive's own start rate. Commit `ec34593b`, flown at step 5 with the rate restored to 9 by readback.

## Big picture

**The hold flush works on hardware.** FW 35 added the hold flush, the bridge's suppress-edge frame with vel_ff 0, on 2026-11-01, and it went to the robot unmeasured. On the bench it does what it was written for. When a Leg's encoder frames stop, the drive now holds at the last command it received, within a third of a millimetre. FW 33 let the Leg run on 3.5 mm. The cost is a current step of about 5-6 A, under the 10 A fallback threshold and below the 7.3 A the design note predicted. The pre-registered vel_ff-ramp fallback is not needed.

**Why it took a new probe.** The 2026-11-01 Sitting row could not have flown as written. FW 52's Armed gate refuses the SDO write it used. The robot records held nothing either: no launch log and no bag since FW 35 shows the stale fault, so this bench run is the only hardware evidence. Writing the gap over the drive's own USB also improved the measurement. It reads the drive's held command directly, instead of inferring it from 100 Hz bridge echoes. The audit caught a timing trap before the Sitting: the original gap starts would have frozen the Leg exactly at the triangle's turns, where a broken flush and a working one look the same.

**What it means.** One piece of the "ODrive state diverges from what the bridge commanded" class is now closed for Legs. The Hand's flush (FW 49, BUG-105) is covered by native tests only.

**Next.** BUG-226 starts by checking each of the three remaining Hand instances against FW 56 source. All are low priority. No further bench-leg Item waits.

## Estimates

`python tools/sitting_times.py record 2026-12-13-bench-leg` wrote nothing: "no usable launch log overlaps the sheet's saved_at range". This sheet had no launch, and the tool keys on launch logs, so no row was hand-written. The step saves span 16:09:21 to 16:20:22, so the flown part took about 11 min against 40 min hand-written and 12 min data-based.

## Verification

- 2026-12-13, `python tools/probes/lead_clamp_gap_bench.py --analyse temp/probes/lead_clamp_gap_bench/20261213_162004_fw56`: `BUG-19 verdict: PASS`, and the table matches the operator's console.
- The run's `meta.json` reads `usb_rate_ms_start` 9, `usb_rate_ms_end` 9, `usb_poll_errors` 0 and 2841 USB samples.
- The run's `events.jsonl` shows all 11 rate writes ok, each read back.
- 2026-12-13, `pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_docs_links.py tests/sim/test_map_items.py tests/sim/test_sitting_sections.py tests/sim/test_mapkit_sheet.py tests/sim/test_plans_index.py`: 164 passed, 1 failed. The failure was the legacy-ID check on the results file: it quotes BUG-19's criterion verbatim, and that criterion names the 2026-11-01 logbook slug. The token was pinned with `python tests/sim/test_no_legacy_item_ids.py --pin`, and `test_no_legacy_item_ids.py` then gave 22 passed.
