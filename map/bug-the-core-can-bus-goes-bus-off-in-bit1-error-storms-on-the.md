---
id: BUG-193
kind: bug
title: The core CAN bus goes BUS_OFF in bit1 error storms on the bridge's transmit side with no ACK errors, the 2026-07-31 signature again
status: in_progress
created: '2026-12-07'
updated: '2026-12-07T12:28:46Z'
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

- setup: bridge-cycled
- why: First check the 2026-12-07 loom swap against FW 57's role map and read whether the bit1 errors followed the loom to CAN1 or stayed with the old CAN2 channel; then find the part that holds the core CAN bus dominant, with the robot unarmed.
- do:
  - Swap check (FW 57, before anything else): confirm the USB serial boot line reads `[boot] can-bridge bus roles: jugglebot=CAN1 ball_butler=CAN2 wave_camera=CAN3` and the bridge node logs the same `can-bridge bus roles:` line with no MISMATCH ERROR. Check the cables match it: the Jugglebot loom on the CAN1 transceiver, Ball Butler on CAN2, the Wave camera on CAN3. With the 45 V off (the drives run on 12 V logic power), confirm all seven Jugglebot drives (Legs 0-5 and the Hand) are heard. Then hold ten minutes, Legs and Hand Idle, nothing armed, reading the Jugglebot bus error counters by kind (bit0, bit1, ack, crc, form, stuff, TEC steps) at the start and the end.
  - Power off. Measure CANH to CANL end to end and write it down (60 ohm expected).
  - Power on, launch up, Legs Idle. Wiggle each Platform loom connector in turn and watch the CAN error counters on the GUI.
  - Attach a listen-only sniffer or scope. Hold 2 minutes and record the error rate.
  - Console self-test (FW 57), Legs and Hand Idle, nothing armed: type `cantest` at the bridge console at step 1 (cold) and again at each wiggle (while the counters move). Read the `jugglebot (CAN1)` VERDICT line. Loopback clean with normal mode erroring means transceiver or bus; both erroring means the controller or its Teensy pin; both clean means not reproduced. Record the full output.
- pass: The swap check reads as: errors gone over the ten minute hold = the old CAN2 channel was at fault (the fix stands, no further hunt); errors still there on CAN1 = the loom, a node or the termination, so carry on with the steps below. End-to-end resistance is 60 ohm, a 2 minute hold shows 0 TX errors, and the cause of any storm is named by the wiggle, sniffer or swap result.
- record: The boot role line, the seven drives heard (yes or no each), the Jugglebot bus counters by kind at the start and end of the ten minute hold; the `cantest` output at each step, the resistance, which connector changed the count, the sniffer or scope capture path, the error counts per hold with each controller.
- minutes: 60

## Progress

- 2026-12-07: the owner swapped the looms (Jugglebot core bus now on the bridge's CAN1 transceiver, Ball Butler on CAN2, Wave camera stays CAN3). FW 57 maps jugglebot to CAN1 from the new can_bus.bridge_roles table, prints the map at boot and in BridgeIdentity; the host refuses to arm on a mismatch. Next: the swap check in the Sitting section.
