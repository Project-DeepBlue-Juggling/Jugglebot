---
id: BUG-193
kind: bug
title: The core CAN bus goes BUS_OFF in bit1 error storms on the bridge's transmit side with no ACK errors, the 2026-07-31 signature again
status: complete
created: '2026-12-07'
updated: '2026-12-09T09:31:26Z'
owners: []
priority: high
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: hypothesis
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
- logbook/2026-12-09-sitting-debrief.md
filed_by: claude
---

The core CAN bus (Legs, Hand, Platform Teensy) went BUS_OFF in bit-error storms at the Sitting of 2026-12-07, three times in launch 1 and once in launch 2. Each BUS_OFF forced a Fault and a Stow. No drive faulted. This is the 2026-07-31 signature again, now on the bridge's CAN2 controller. The failing part is not identified.

## Evidence

- Errors are transmit side: TEC climbs, REC stays near 0, almost all are bit1 errors (the bridge sends recessive and reads dominant) with bit0 at 0 and ACK errors at +2 in 45 minutes.
- Launch 1 totals: tecInc +134,577, bit1 +10,815, stuff +3,307, form +2,193, crc +105. Launch 2: tecInc +72,514, bit1 +7,002, form +3,041, stuff +1,628, ack 0.
- Every axis stayed Closed-loop with active_errors 0 and disarm_reason 0. Bus voltage held 45.2 V. FET temperatures were flat at 33 to 39 C.
- No robot_state gap over 75 ms and no UDP link loss. The storms continued with the Legs Idle and nothing streaming.
- Same signature as logbook entry 2026-07-31-can3-drive-path-fault-jugglebot-to-can2 (bit1-dominant transmit corruption through error-passive to BUS_OFF).

## Timeline (2026-12-07)

- 10:57:53: first of seven one-second blips (699 TX errors in 36 minutes, TEC 0).
- 11:26:57: first sustained storm (570 to 3439 errors per second, TEC 147). The Platform was holding still. It stopped by itself at 11:27:30.
- 11:34:07 to 11:35:45: second storm. BUS_OFF samples at 11:34:10 and 11:35:41 forced Faults and Stows.
- Launch 2 (after the owner rebooted the Jetson and the bridge restarted): counters already moving at the first sample, 2.5 minutes after bridge boot, before Homing. BUS_OFF at 11:44:31.
- Balls hit a Platform strut and the Platform top before the onset. That is a lead, not a finding.

## Ruled out

- The Jetson, the UDP link, the commanded motion and the stream: storms ran with the Legs Idle and survived a Jetson reboot and a bridge restart.
- The held branch: the counters moved before any motion in launch 2.
- A drive fault, bus voltage sag, temperature, one axis worse than the others, the firmware CAN_BUS_DOWN Stow.

## Not determined

- Which part fails: the bridge CAN2 transceiver, the hub connector, the Platform loom, termination, or one node pulling the bus dominant.
- Why the storms start and stop abruptly (0 to over 1000 errors per second in 2 s). An intermittent contact fits better than a load weakness.

## Bench checks, in order

1. Measure end-to-end bus resistance across CANH and CANL with power off. Expect 60 ohm.
2. Wiggle test of the Platform loom connectors with the bus alive, watching the bridge error counters.
3. Listen-only sniffer or scope on CANH/CANL at the bridge and at the far end during a 2 minute hold at the Active pose.
4. Swap which bridge controller carries the bus for one hold, and see whether the bit1 storm follows the port or stays with the loom.

Console lines naming a CAN bus fault, its onset and its counters are approved and being built separately (logging only).

## Sitting

- setup: level, armed
- why: The fault was traced to a high-resistance loom connector, re-seated on 2026-12-08 (bus about 60 ohm; a 60 min soak, a connector flex, 10 min at 45 V and a 59 s Armed juggle test all had 0 errors). The 2026-12-07 storm came 36 minutes into a launch, so only a full-length Sitting shows that the repair holds.
- do:
  - After Homing, read bus1_health and can3_errors from /link_status and write them down with the clock time (the counts run since the bridge last booted).
  - Keep that one launch up for the whole Sitting, at least 45 minutes, while the other Items fly.
  - Before standing down, read both again with the clock time, and grep the launch log for the core bus lines.
- pass: at least 45 minutes between the two reads, every error count in can3_errors the same in both, bus1_health OK in both, and no "Jugglebot core bus (CAN3) degraded" line and no "Fatal CAN bus issue" Fault in the launch log.
- record: both reads with their clock times, and every core bus line. If errors return, note which connector was touched last; the suspects are the ODrive 3 end of the 2-3 cable and the ODrive 1 end of the 0-1 cable.
- minutes: 5

## Sitting result (2026-12-09 20:30)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 25) [derived: /link_status read from the bags (bus1_health, can3_errors): ~/Desktop/rosbags/2026-12-09_18-58-43 first sample 18:58:48 and last 19:34:13 (21249 samples),
  - ~/Desktop/rosbags/2026-12-09_19-34-38 first 19:34:43 and last 19:44:38 (5953 samples): in every sample bus1_health OK and can3_errors flt=0 sust=0 tec=0 rec=0 tecInc=0 recInc=0 ack=0 crc=0 form=0 stuff=0 bit0=0 bit1=0 txctx=0 rxctx=0 gated=0 (a single distinct row per file), fault_state NONE. Span 18:58:48 to 19:44:38 = 45 min 50 s.
  - Operator reads: step 11 19:25 and step 25 19:44, both all-zero and OK (step 3's read time and text were not recorded: step 3 comments empty, step saved 18:59:10, so the operator's own pair is 44 to 45 min and the bag samples settle the 45 min). grep 'core bus (CAN3) degraded|Fatal CAN bus issue' in both launch logs: no match.
  - Caveat: the 45 minutes span two launches (restart at 19:34:38 after the skill_node hang, no Homing, no bridge or board power cycle recorded); the 'Do' says keep that one launch up, the pass text does not mention launches and the bag counters are the board's since its boot.]

## Progress

- 2026-12-08: 2026-12-08: looms swapped, FW 57 flashed (jugglebot=CAN1). The storm FOLLOWED THE LOOM to the CAN1 port: 16 bit1 at boot, cantest 100 gave bit1 447 form 215; CAN3 to the Wave adapter clean. FW 57 CAN1 registers match FW 56. Prime suspect is now the loom, a connector or a node, not the old transceiver. Next: power-off resistance and wiggle, one ODrive alone on CAN1, bisect.
- 2026-12-08: Owner found a high-resistance loom connector (ODrive 3 end of the 2-3 cable, or ODrive 1 end of the 0-1 cable) and re-seated it; the bus now reads about 60 ohm. FW 57 reflashed with jugglebot=CAN2, ball_butler=CAN1. A 60 min soak, 45 V off and unarmed, had 0 errors in 8.1 M frames. Still to show: connector flex, 45 V on, motion.
- 2026-12-08: Connector flex clean, 10 min at 45 V clean, then a juggle test on FW 56 (bag 2026-12-08_22-56-51): columns 20 of 20 caught, 59 s Armed at 64 % bus load, 0 CAN errors. Close after a full-length Sitting stays clean; the 2026-12-07 storm came 36 min in.
- 2026-12-09: Passed at the Sitting of 2026-12-09: 45 min 50 s of /link_status (18:58:48 to 19:44:38, two launches, no bridge power cycle) with every can3_errors counter 0 and bus1_health OK throughout, no degraded or Fatal CAN line; the 2026-12-08 loom connector re-seat holds. If storms return, suspect the ODrive 3 end of the 2-3 cable and the ODrive 1 end of the 0-1 cable first.
