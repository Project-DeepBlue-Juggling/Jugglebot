# Teensy 4.1 can-bridge firmware

The new dedicated CAN microcontroller from
[`plans/archived/teensy-can-offload.md`](../../../../plans/archived/teensy-can-offload.md).
It owns all leg-ODrive CAN traffic (offloaded from the Jetson), is the system
time-sync **master**, and talks to the Jetson over a point-to-point UDP link.

> **Status: flashed + hardware-validated (2026-07-04).** This firmware was
> flashed to the can-bridge Teensy 4.1 on 2026-07-03 and passed all 7 powered
> validation checks on 2026-07-04 — see
> [`logbook/2026-07-02-canhub-hardening-tier2.md`](../../../../logbook/2026-07-02-canhub-hardening-tier2.md).
> The fresh-eyes hardening pass is complete and archived
> ([`plans/archived/canhub-hardening.md`](<../../../../plans/archived/canhub-hardening.md>)).
> The original build-out (phase status, autonomous decisions, the initial
> hardware-validation checklist) is archived under `plans/archived/` as
> `2026-07-05 HANDOFF-teensy-can-offload-firmware-wip.md`.

## Board & toolchain

| Item | Value |
|------|-------|
| Board | **Teensy 4.1** (IMXRT1062, 600 MHz Cortex-M7) |
| Core | Teensyduino **1.59+** on Arduino IDE 2.x (or `teensy` platform in PlatformIO) |
| CPU speed | 600 MHz |
| Optimize | "Faster" (`-O2`) or "Fastest" — the 500 Hz interp wants the cycles |
| USB type | Serial (debug console only; data path is Ethernet) |

## Libraries

The exact library + toolchain versions the flashed firmware was built against are
**pinned in `platformio.ini`** (`platform` + `lib_deps`) — build from there, don't
re-pin by hand (Fable-5 hardening [15]). The table below is the purpose/notes
reference:

| Library | Purpose | Notes |
|---------|---------|-------|
| **freertos-teensy** | RTOS | `tsandmann/freertos-teensy` (pinned by commit; the originally-cited greiman `FreeRTOS_TEENSY4` fork is 404). Umbrella header `arduino_freertos.h` (see `freertos_shim.h`). |
| **QNEthernet** | UDP/lwIP over the built-in MAC | `ssilverman/QNEthernet` (pinned by version); supersedes NativeEthernet. Needs the PJRC Ethernet kit (DP83825I PHY). |
| **FlexCAN_T4** | all three CAN buses | bundled with PlatformIO's Teensy package |

## Generated / shared headers (do not hand-edit)

These are copied/generated from `config/` by the codegen — regenerate, don't edit:

- `protocol_config.h`, `hardware_config.h` — `python config/generate_config.py`
- `udp_protocol.h` — `python config/generate_udp_protocol.py`

`canbridge_config.h` and `axis_state.h` are hand-authored firmware config.

## Pin map

Three subsystem-isolated CAN buses (ADR-0013), one per ROLE. Which controller
each role runs on is one table, `config/protocol_config.yaml` `can_bus.bridge_roles`
(FW 57); the pins belong to the controller (FlexCAN_T4 silicon-fixed DEF mux, the
library default the firmware runs):

| Controller | Teensy 4.1 pin (TX / RX) | Role today (FW 57, 2026-12-08) |
|--------|----------------|-------|
| CAN1 | 22 / 23 | `ball_butler`: BB Teensy + its pitch and Hand ODrives |
| CAN2 | 1 / 0 | `jugglebot`: 6 Leg ODrives + Hand ODrive + Platform Teensy 4.0 |
| CAN3 | 31 / 30 | `wave_camera`: the Wave camera adapter (ESP32), or a catching cone on the same drop; firmware tolerates a partner-absent bus (no bus-off) |
| Ethernet | dedicated MAC pads | PJRC Ethernet kit 6-pin ribbon |
| LED | 13 | On-board; 1 Hz blink = scheduler alive |

History of the Jugglebot role: CAN3 until 2026-07-31, then CAN2 (CAN3's drive
path failed under the 8-node load,
`logbook/2026-07-31-can3-drive-path-fault-jugglebot-to-can2.md`), CAN1 from
2026-12-07 (bit1 error storms and BUS_OFF on CAN2, BUG-193; the owner swapped the
looms), and CAN2 again from 2026-12-08 (the storm had followed the loom to CAN1). Wire-slot names (`bus1_health`, `can3_errors`) are historical, keyed to
the Jugglebot ROLE, and never follow a swap: the controller is in the boot line,
in `BridgeIdentity` and in the host's console lines.

### Swapping bus roles

1. Edit the controller of the roles you move in `config/protocol_config.yaml`
   under `can_bus.bridge_roles` (three roles, three different controllers; a role
   listed in `bridge_roles_need_fd` must sit on CAN3, the only FD controller).
2. `python config/generate_config.py` and `python config/generate_udp_protocol.py`
   from the repo root; commit the regenerated headers. The generator refuses a
   duplicate controller, and `can_roles.h` static_asserts the same rules.
3. Rebuild and flash this firmware (`pio run -e teensy41 -t upload` from this
   directory, launch down) and rebuild the ROS package so the host expects the
   same map.
4. Move the looms to match. The USB serial boot banner must then read, for
   today's table:
   `[boot] can-bridge bus roles: jugglebot=CAN2 ball_butler=CAN1 wave_camera=CAN3`
   and at connect the bridge node logs the same `can-bridge bus roles: ...`
   line. If the board's map differs from the host's table the node logs a
   `can-bridge bus role MISMATCH` ERROR and refuses to arm.

The firmware derives everything controller-specific from the table: the
`FlexCAN_T4` instance types (`can_buses.cpp`), the ESR1 base each role's error
counters are read from, the `[cantiming]`, `cantest` and boot-line bus names.
What moves with a role: its decode, rings, presence gate, mailbox layout
(`setMaxMB(24)` is the Jugglebot role's) and baud (1 Mbps classical for all).

120 Ω termination on each of the three CAN bus ends. CAN3 is the FD-capable
peripheral, run classical 1 Mbps today (the ODrive firmware is classical-CAN
only); a future CAN-FD upgrade is a config change, not a rewire.

> **Pin-direction note.** ADR-0013 and the parent plan list CAN2 and CAN3 TX/RX
> *reversed*; the FlexCAN_T4 silicon mux above (CAN2 TX 1 / RX 0, CAN3 TX 31 /
> RX 30, also `can_roles.h`) is authoritative — see the firmware-three-bus HANDOFF decision D1.

## Network

Static, point-to-point, **no DHCP / no mDNS**:

- Teensy `192.168.42.2` / `255.255.255.252` (`/30`), no gateway.
- Jetson `192.168.42.1` (see the parent plan's "Jetson network setup").
- UDP ports: **5005** stream (setpoint dn; telemetry/diag/profile/heartbeat up),
  **5006** RPC (request/response). Protocol: [`docs/teensy-udp-protocol.md`](../../../../docs/teensy-udp-protocol.md).

The PHY is held in reset until `Ethernet.begin()` runs (in `net_ethernet_begin()`),
so the Jetson adapter's link lights stay dark until this firmware boots — expected.

## Build & flash

**Arduino IDE:** open `Teensy_code_canbridge.ino`, select Teensy 4.1, set CPU
600 MHz / Optimize Faster / USB Serial, Upload.

**PlatformIO** (env `teensy41` — the authoritative build; pins platform + libs):

```bash
pio run -e teensy41                 # compile
pio run -e teensy41 -t upload       # flash the attached Teensy (soft-reboots into the bootloader)
pio device monitor                  # serial debug console @ 115200
```

On the Jetson the upload calls a locally-built `teensy_loader_cli` directly
(PlatformIO's bundled uploader is glibc-2.34, which Ubuntu 20.04 can't run) — see
`platformio.ini` for the full flash/toolchain notes.

### Bench system-ID variant (`teensy41_bench_sysid`) — never flash to the robot

A one-off measurement build for on-wire gain-ladder / system-ID runs on the
single-leg bench rig. It sets `BENCH_SYSID_BUILD=1` (default `0`, defined in
`canbridge_config.h`), which lifts three measurement blind spots:

* **250 Hz telemetry** (was 100) — un-aliases a pos_gain-90 loop (~14 Hz
  closed-loop BW) that 100 Hz telemetry samples too coarsely;
* **100 Hz knots** (`SEGMENT_T_S` 0.010, was 0.025) — the honest chirp ceiling is
  otherwise knot-bound at 8 Hz (`knot_stream_top_freq = knot_hz/5`);
* **250 Hz forced `DIAGNOSTIC` on axis 0** — `iq_measured` is carried only by the
  on-change-gated `DIAGNOSTIC` (>0.5 A / 1 Hz), so the current-rail and vel_gain
  quiescent-buzz ladder ceilings are invisible on the wire without it.

It changes **cadence/timing only — zero wire-format change** (same structs,
fields, protocol version), and with the flag off the binary is byte-identical to
`env:teensy41` (every use sits behind `#if BENCH_SYSID_BUILD`).

```bash
pio run -e teensy41_bench_sysid     # compile the bench variant (do NOT -t upload to the assembled robot)
```

The Jetson harness **must** then run with `--knot-hz 100` so knots arrive every
10 ms (matching `SEGMENT_T_S`); a 40 Hz stream against a 0.010 s segment re-latches
each Hermite segment before it completes and distorts the velocity profile.

### Bus-headroom probe variant (`teensy41_unified7_bench`) — RETIRED at FW 17

The Phase 0 probe-3 bench variant (`UNIFIED7_BENCH_BUILD`, the runtime-toggled
7th hold frame with the `bench7` console toggle) was **retired on 2026-09-02**
when FW 17 landed the real streamed hand lane: the 7th frame is now a
first-class interpolated channel (`leg_interp.cpp`, gated on `HAS_HAND` alone
since FW 21), so the probe would have been a second producer of
the very frame it existed to measure. Its safety accounting survives in the
real lane: the unseen-skip rule (never transmit before the first axis-6 encoder
frame) and the stale-hold counting both live on in the `[hand7]` console census.

The variant flew exactly once — 2026-08-30, results in
`tests/hardware/session_unified7_bus_headroom.md` (utilisation 62.2 %, zero
deferral, drop rate does **not** follow TX rate). If that runbook's un-flown
arms C/D are ever authorised, rebuild the variant from git history (last
present at the FW 16 tree) rather than re-adding a parallel 7th-frame producer.

## torque_ff ingest clamp (firmware backstop — landed 2026-07-14, needs a reflash)

`leg_interp.cpp`'s UDP setpoint ingest (`interp_on_setpoint`) bounds each leg's
`|torque_ff|` to `Dynamics::TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM` (**0.25 wire-Nm**
≈ 4.5 A, generated from `hardware_config.yaml` →
`dynamics.torque_ff_firmware_clamp_wire_nm`) before the frame is staged.

* **Clamps, never rejects.** An oversized torque with valid pos/vel is a
  torque-path bug; rejecting the frame would starve the interp into the
  `SETPOINT_STALE` E-STOP — converting a torque bug into a position-control outage
  mid-motion. (A NaN in any field still drops the whole frame — the isfinite
  trust-boundary gate is unchanged.)
* **Layer 2 of 3.** The Jetson `SetpointPump` clamp (0.15 true-Nm × 0.9673 Kt
  wire scale = 0.1451 wire-Nm since the 2026-07-15 Kt measurement) binds first
  on the production path; this backstop
  catches a Jetson-side bug or a pump bypass (the direct-frame bench harnesses);
  the ODrive 10 A current clamp is the last resort. 0.25 wire-Nm sits well under
  the ~0.55 wire-Nm point where the FF would consume the whole current budget and
  the position loop loses all authority.
* **Observability.** When the clamp binds, the firmware sets the per-leg
  `torque_clamp_mask` (bit *i* = leg *i*, recomputed on every ACCEPTED setpoint),
  uplinked on **`HeartbeatT2J.flags` bits 8-13** (`HeartbeatT2JFlags::
  TORQUE_CLAMP_MASK` / `HEARTBEAT_TORQUE_CLAMP_SHIFT`) — free bits of the
  existing u32, so **no payload-size change and no `PROTOCOL_VERSION` bump**
  (an old parser ignores the bits; a new parser reads 0 from an old firmware).
  The bridge node mirrors it to `/link_status` as `torque_clamp_mask`, exactly
  like `lead_clamp_mask`.
* ⚠️ **Dormant until flashed.** This clamp runs on the Teensy: until the
  can-bridge is reflashed with a build containing it, the wire behaviour is
  unchanged (pump clamp only, int16 saturation at ±3.2767 wire-Nm downstream)
  and `torque_clamp_mask` always reads 0.

Native tests: `tests/firmware/native/test_leg_interp.cpp` ("torque_ff ingest
clamp"); parser tests: `tests/teensy_link/test_protocol_codec.py`.

## FW 57 / protocol 16 — the Leg lane, the choke, ladder ownership, sustained BUS_OFF

Design: `logbook/2026-12-07-fw57-ladder-lane.md`. Built, NOT flashed; nothing here has run on hardware.
Items: BUG-194 (fast lowering), BUG-195 (a single BUS_OFF sample), BUG-196 (Guard-only exit).
Invariants: `INVARIANTS.md` I-FW-24, I-FW-25, I-FW-26 (`ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md`).

- **One choke for every Leg position frame (I-FW-24).** `leg_position_tx()` in
  `leg_interp.cpp` bounds each Leg Set_Input_Pos against the last one sent to that
  Leg: `V_b x max(dt, 2 ms)`. Two bounds: the stream's backstop 9.25 rev/s
  (0.0185 rev per 500 Hz tick, `leg_stream_backstop_rps`; owner tightened it from 12,
  which equals the drive limit and would not have slowed anything) and the lane's
  2.5 rev/s (0.005 rev per tick). A frame past the bound is clamped onto it, counted
  and reported, never dropped and never a Fault. Raise the stream bound if the Sitting
  Leg speed limit goes above about 650 mm/s (a test fails if the planned peak exceeds it).
- **The Leg lane.** ACTIVATE, its RETURN, DEACTIVATE, the freeze and the deferred Stow
  ramp each Leg from the 500 Hz ISR (accel 30 rev/s^2 for ladders, 10 for the deferred
  Stow, brake 30, cruise 2.5 rev/s) in PASSTHROUGH. No far one-shot target and no
  TRAP_TRAJ for a Leg; the drive input mode is no longer safety-bearing.
- **A running ladder owns its drives (I-FW-25).** While HOME, ACTIVATE, DEACTIVATE,
  HAND_MOVE_TO or the deferred Stow owns an axis, SET_CONTROLLER_MODE, SET_VEL_CURR_LIMITS,
  SET_POS_GAIN, SET_VEL_GAINS, SET_ABSOLUTE_POSITION, SDO_WRITE and SET_AXIS_STATE
  CLOSED_LOOP on it answer `ERR_LADDER_ACTIVE` (0x000B) with nothing on CAN; CLEAR_ERRORS,
  SDO_READ and IDLE pass. An arm while a ladder owns a drive is not honoured
  (`arm_refused_ladder`). The heartbeat carries the ladder bits (flags 23-27), phase,
  owned and holding masks.
- **LADDER_EVENT** (MsgType 0x98, `PORT_EVENT`, sent three times under one seq like
  STOP_EVENT): every ACTIVATE, HAND_MOVE_TO and DEACTIVATE end that is not OK (ABORT,
  RETURN_START, TIMEOUT, HAND_PARK_TIMEOUT, END_FAILED), plus ARM_REFUSED and
  STREAM_SUPPRESSED (HELD and SLEW_CLAMP are defined but not posted; a clamp is only
  counted; HOME and the deferred Stow post no event), with
  phase, reason, holding mask and per-axis target, position, velocity, mode and result.
  The host logs each at ERROR.
- **Safety counters** (heartbeat 428 B): `leg_slew_clamps`, `leg_slew_excess_max`,
  `leg_tx_refused`, `lane_start_refused`, `stream_suppressed_ticks`, `ladder_tx_fail`,
  `txq_jb_overwrites`, `arm_refused_ladder`. All should read 0 in a healthy run.
- **The Hand never holds the Legs.** The Legs end ACTIVATE_OK at their own arrival (band
  0.01 rev); the Hand's park tolerance is 0.03 rev (`hand_target_reached_pos_tol_rev`,
  Hand only). An unparked Hand is IDLEd and reported at the 10 s clock. The park target
  is NOT re-sent (owner: never blind-re-dispatch a Hand move).
- **BUS_OFF is an episode (I-FW-26).** `busoff_episode_step()` (`can_buses.h`) opens an
  episode at a bus-off entry, keeps it open while entries recur within 20 ms
  (`can_busoff_episode_gap_ms`) and sets heartbeat flags bit 28 BUSOFF_SUSTAINED once it
  has been open 50 ms (`can_busoff_sustain_ms`), held 200 ms after it closes. A single
  1.4 ms bus-off never raises a Fault. The firmware command gate still refuses on an
  instantaneous BUS_OFF (owner decision).
- **Versions:** `FW_VERSION` 57, `PROTOCOL_VERSION` 16; a host on the other protocol is
  dark by design and now logs one ERROR naming both versions
  (`teensy_link/client.py::_note_version_mismatch`).

## Serial console reference

The USB-serial debug console (`/dev/ttyACM0` @ 115200) prints one block per
second from `task_diag`. Every field, line by line:

### `[diag]` — link + firmware vitals

`link=1 fault=0 rx=N tx=N crc_err=N seq_gaps=N drain_cap=N synced=1 heap=N`

| field | meaning |
|---|---|
| `link` | Jetson UDP link state: 0 INIT (no Jetson heartbeat yet), 1 UP, 2 DEGRADED (missed heartbeats), 3 LOST |
| `fault` | fault-machine state: 0 NONE, 1 SETPOINT_STALE, 2 LINK_LOST, 3 MOTOR_OVERSPEED, 4 MAX_DEVIATION, 5 ODRIVE_FATAL (active error/disarm — incl. plain undervoltage when 45 V is off), 6 CAN_BUS_DOWN (Jugglebot bus RX silent > 2 s), 7 MOTOR_FB_STALE |
| `rx` / `tx` | cumulative UDP frames received from / sent to the Jetson (tx runs ~320/s: 100 Hz telemetry + 100 Hz hand echo + 100 Hz platform/BB traffic + 10 Hz heartbeat + diagnostics) |
| `crc_err` / `seq_gaps` | UDP frames dropped on bad CRC-16 / gaps seen in the Jetson's frame sequence counter |
| `drain_cap` | ticks the UDP RX drain budget bound with datagrams still queued (0 in health) |
| `synced` | `time_synced()`: 1 = wall-clock anchored by a fresh Jetson time-of-day response. **0 whenever ROS2/the UDP link is down — and the 100 Hz 0x7DD time-sync broadcast is withheld while 0.** |
| `heap` | free FreeRTOS heap (bytes) |

### `[canhealth]` — per-bus health, by role (`jugglebot`, `bb`, `cone` = the third bus; controllers from the role table)

`sync=1 hwm=9 capHit=0 err=N flags=0x2c rec=N tec=N flt=active fltNow=active gated=N chg=N`

| field | meaning |
|---|---|
| `sync` | LIVE ESR1.SYNCH: 1 = the controller is locked onto the bus right now (the cleanest "bus electrically alive" indicator). Not sticky. |
| `hwm` | peak RX-buffer occupancy at a service tick (single digits in health; →256 means the CAN-RX task is starved) |
| `capHit` | ticks the per-tick RX drain budget bound with frames still queued (overflow precursor; must stay 0) |
| `err` | cumulative **wire-error** snapshots (ESR1 captures with ≥1 error-type bit set). **0 on a healthy bus.** A lower bound during a sustained identical-error storm (the library's change-detect captures a repeated identical ESR1 once) — `tecInc`/`recInc` on `[canerrs]` stay rate-accurate there. *(Captures from before 2026-07-05 printed the raw change counter — now `chg=` — under this name.)* |
| `flags` | sticky-since-boot OR of wire-error types ever seen: 0x01 ACK, 0x02 CRC, 0x04 FORM, 0x08 STUFF, 0x10 BIT0, 0x20 BIT1 (e.g. `0x2c` = FORM+STUFF+BIT1 — the 12 V supply-ramp signature) |
| `rec` / `tec` | **high-water marks** (not live values) of the RX/TX error counters. CAN fault confinement: ≥96 warning, ≥128 error-passive, TEC ≥256 bus-off. `tec=128` exactly = the passive-ACK cap: something transmitted into a partner-less bus. Live values are `recNow`/`tecNow` on `[canerrs]`. |
| `flt` | **worst-ever** fault confinement since boot (sticky): `active` / `passive` / `BUSOFF`. **Known-benign signature (bench-confirmed 2026-07-06):** a mid-session 12 V CAN power-cycle leaves `flt=BUSOFF` + `tec≈254` sticky for the rest of the session — the supply ramp's BIT1/STUFF garbage hits resumed TX at +8 TEC apiece on top of the closing-window 128 pin, punching through 256 into a milliseconds-scale bus-off that auto-recovers (BOFFREC=0) before the next 1 Hz print. `fltNow` never shows it and no gate misbehaves; the fresh-**boot** rule (flt/tec must not exceed `passive`/128) still holds because sticky state resets at boot. |
| `fltNow` | **live** fault confinement at the last 1 kHz service tick (recovers when the bus does). Together with RX staleness this drives the per-bus health classification (2026-07-05 bus-off wiring): live `BUSOFF` → health `BUS_OFF`; live `passive` **or** RX silent > 2 s → `WARN`; else `OK` (`UNKNOWN` until the first frame). Each bus classifies independently from its own registers/timestamps, but only the **Jugglebot bus's** health gates motion — and since 2026-07-29 the gate is SHARED and SUSTAINED-only: `jugglebot_commands_allowed()` is the single enforcement point (the homing/activate/deactivate gates now call it instead of re-deriving from this enum), and it refuses on BUS_OFF instantly, on RX-stale > 2 s, but on error-*passive* only once `fltNow` has held `passive` continuously for `CAN_PASSIVE_SUSTAIN_US` (1.0 s). An instantaneous `fltNow=passive` shown here is therefore NOT an outage — error-passive is transient by construction, and gating on it caused the 2026-07-29 CAN3 flap (`logbook/2026-07-29-can3-bus-health-flap-hand-sensor-poller.md`). `bus1_health` on the uplink still reports the instantaneous state on purpose, so this print and `/link_status` keep telling the truth; the `sust=` field on `/link_status`'s `can3_errors` row is what says the gate is actually refusing; the BB bus's health feeds only the `bus2_health` uplink slot and this print (the cone bus only this print) — BB commands stay gated on BB-heartbeat presence. WARN keys on error-passive (128), not the CAN warning level (96), so the 12 V-ramp REC burst (~121) never flags it. |
| `gated` | TX attempts refused by the bus-partner presence gate (no partner frame within 5 s — see `BUS_PARTNER_STALENESS_US`). Non-zero = the gate is protecting a dead/unpowered bus from un-ACKed TX. |
| `chg` | raw ESR1-*change* snapshot counter — any change in the masked ESR1 bits captures one, **including benign IDLE/RX/TX activity flips**, so it climbs continuously with traffic (~200/s with the 100 Hz 0x7DD active). Not an error signal; its one use is liveness of the capture machinery (frozen at 0 = snapshot path broken, so `err=0` would be meaningless). uint32, wraps harmlessly after ~8 months of continuous traffic. |

### `[canerrs]` — per-type wire-error attribution (printed once a bus has any wire error or TEC/REC movement)

`ack=N crc=N form=N stuff=N bit0=N bit1=N txctx=N rxctx=N tecNow=N recNow=N tecInc=N recInc=N`

| field | meaning |
|---|---|
| `ack` | ACK errors: our TX not acknowledged (partner absent / dying bus) — TX-side |
| `crc` / `form` / `stuff` | RX-side wire errors (noise, signal integrity, supply-ramp garbage) |
| `bit0` / `bit1` | TX bit-monitor errors: sent dominant read recessive / sent recessive read dominant |
| `txctx` / `rxctx` | how many **wire-error** snapshots were captured while the controller was transmitting / receiving (TX-vs-RX attribution of the errors themselves) |
| `tecNow` / `recNow` | **live** TX/RX error counters at the last 1 kHz service tick (decay −1 per clean frame; falling = recovering, pinned = sustained fault) |
| `tecInc` / `recInc` | cumulative positive deltas of the live counters (TEC +8 per TX error, REC +1/+8 per RX error — compare rates, not magnitudes). Zero increments = zero wire errors, whatever `err` says. |

### `[canesr1]` — raw ESR1 words of fresh INTERESTING snapshots (up to 8 most recent)

`+N: 0004040a ...` — `+N` = interesting snapshots since the last print. Only
snapshots with an error-type bit set, or a warning/bus-off interrupt crossing
(TWRN_INT/RWRN_INT/BOFFINT), are recorded — benign IDLE/RX/TX phase flips are
counted in `chg=` but not ring-recorded (they would flush a real error word out
of the 8-deep ring within ~40 ms at traffic rates). **Silent on a healthy bus.**
Error bits live at 15:10 (BIT1,BIT0,ACK,CRC,FORM,STUFF); bits 5:4 = fault
confinement; bits 8/9 = RX/TX warning (levels), 16/17 = their one-shot crossing
interrupts; bit 18 = SYNCH; bits 7/6/3 = IDLE/TX/RX activity.

### `[cantiming]` — decoded bit-timing registers (first tick + every 60 s)

Ground truth of what the silicon runs: CAN root clock (`CCM_CSCMR2`), then per
bus the raw CTRL1 and decoded `presdiv/propseg/pseg1/pseg2/rjw`, total time
quanta (`ntq`), computed `rate` and sample point (`sp`). Expected: 24 MHz,
ntq=12, 1 Mbps, sp=75.0 %, sjw=2 (the FlexCAN_T4 `setBaudRate` table result —
all Teensies on the buses use the same defaults).

### `[canhealth] decode_drops` — Jugglebot-bus decode drops + uplink-ring overflows

`short` = DLC < 8 (truncated); `bad_axis` = node id ≥ 7 after the platform-reply
filter. **`bad_axis` ticking at 2 Hz is normal**: it's the Platform Teensy's
0x7DF TRAFFIC_REPORT (every 500 ms), which the decode deliberately doesn't cache.
`cone_fwd_drops` / `cmd_result_fwd_drops` = drop-newest overflows of the cone-frame
and BB-CMD_RESULT SPSC uplink rings (must stay 0; sustained growth = a babbling
partner outpacing the 100 Hz telemetry drain).

### `[axes]` — per-ODrive freshness (legs 0–5, H = hand)

`fresh=7/7 0:s8/12 ...` — each entry is `state/heartbeat-age-ms` + a mark:
`?` never seen, `!` heartbeat stale, `*` active error or disarm-reason set
(uniform `*` with 45 V off is just undervoltage), ` ` (space) healthy.
ODrive states: 1 IDLE, 8 CLOSED_LOOP. `fresh=N/7` counts fully-healthy axes.

### `[guard]` — leg output gate (is the firmware streaming setpoints?)

`mpc_active` = J→T heartbeat arm bit seen; `guard_mode` 0 DISABLED / 1 ENABLED /
2 ESTOP; `output` = interp gate (1 ⇒ sending 500 Hz setpoints to the Jugglebot bus);
`sp_age_ms` = age of the last Jetson setpoint (huge ⇒ none received);
`u0` = latched commanded base position for axis 0 (rev).

### `[bb]` — Ball Butler state cache

`state` (BB state machine) `ball` (ball-in-hand) `yaw/pitch/hand` (encoder
positions, deg/deg/mm) `age` (heartbeat age; `!` = stale).

### `busoff_sim` — synthetic BUS_OFF entries for the bench (FW 57)

`busoff_sim <count 1..1000> <spacing_ms 3..1000>` feeds `count` simulated entries,
`spacing_ms` apart, into the episode timer (first at once); `busoff_sim stop` cancels;
bare `busoff_sim` prints `sim_active entries sustained_eps max_ms open_ms flag`.
`busoff_sim 1 10` is an isolated entry (flag stays 0); `busoff_sim 7 10` is 60 ms of
entries (flag at 50 ms, held 200 ms, `sustained_eps` +1, and the host Faults on it).
Refused while the stream is armed or any ladder runs. It does not touch the real
controller, the instantaneous health word or the command gate. Not a wire short.

### `cantest` — CAN controller vs transceiver vs bus (FW 57 U9, BUG-193)

`cantest [frames 1..200]` (default 100), one pass per bus, each labelled `<role> (CANn)`
from the role table (today `ball_butler (CAN1)`, `wave_camera (CAN3)`, `jugglebot (CAN2)`). First an internal-loopback pass on that controller (FlexCAN `CTRL1.LPB`; excludes
the transceiver and the bus), then a normal-mode pass of the same frames (id `0x7C0`: ODrive
node 62, which nothing uses; no ODrive, Platform Teensy, Ball Butler or cone id is near it).
Error counters by kind (bit0 bit1 ack crc form stuff, TEC steps, TEC/REC) are printed as
deltas for each pass, then one `VERDICT` line per bus:
- loopback clean, normal erroring: transceiver or bus (loom, connector, termination, a node);
- loopback erroring and normal erroring: the controller or its Teensy pin;
- both clean: not reproduced (run it while the counters are moving, a quiet bus proves nothing).
A bus with no partner seen skips its normal pass (an unACKed frame errors by itself).
Refused unless no stream is armed, no ladder runs and every Leg and the Hand report Idle.
Blocks the console about 0.5 s; controller mode is restored on every exit. It cannot tell the
transceiver from the loom: that still needs the scope or sniffer.

## Module layout

```
Teensy_code_canbridge.ino   FreeRTOS scaffold: Ethernet + tasks + scheduler
canbridge_config.h          pins, task table, control constants (ported 1:1)
axis_state.h / .cpp         per-axis state cache (6 legs + hand)
time_base.h / .cpp          micros64 + wall-clock (time-sync master rate owner)
net_ethernet.h / .cpp       QNEthernet static bring-up
udp_link.h / .cpp           framing (CRC-16), RX dispatch, TX, stats           [Phase 3]
udp_protocol.h              generated wire protocol (structs + framing)        [Phase 4]
odrive_protocol.h           ODrive CAN encode/decode (port of odrive.py)       [Phase 5]
can_buses.h / .cpp          FlexCAN_T4 setup + RX dispatch + TX                [Phase 5]
time_sync_master.h / .cpp   0x7DD 100 Hz broadcast + time-of-day RPC           [Phase 5]
telemetry.h / .cpp          100 Hz motor-state + on-change diagnostics uplink  [Phase 6]
leg_interp.h / .cpp         500 Hz Hermite/Taylor ladder (port of motor_guard) [Phase 7]
fault_machine.h / .cpp      fault state machine + watchdog/deferred-stow       [Phase 8]
profiling.h / .cpp          per-task CPU, bus util, RTT, deadline-miss → PROFILE
rpc.h / .cpp                RPC envelope helpers + server dispatcher (PORT_RPC)
ball_butler_protocol.h      Ball Butler command CAN frame encoders
ball_butler_state.h / .cpp  Ball Butler heartbeat cache (decoded fields)
gpio_poll.h / .cpp          Hand ball-present sensor poll (Hand ODrive G02, SDO)
leg_homing.h / .cpp         firmware homing (velocity-limited move to hardstop)
leg_activate.h / .cpp       firmware activate (TRAP_TRAJ move to active pose)
leg_deactivate.h / .cpp     firmware deactivate (TRAP_TRAJ move to STOW, then IDLE)
platform_relay.h / .cpp     typed Jetson→Platform-Teensy relay write RPCs
version_check.h / .cpp      firmware Get_Version sweep + raw-version cache
freertos_shim.h             single include point for the FreeRTOS Teensy 4 port
protocol_config.h           generated shared protocol constants (config/protocol_config.yaml)
hardware_config.h           generated hardware & geometry constants (config/hardware_config.yaml)
extra_script.py             PlatformIO hook: patch the Teensy linker script (.ARM.extab)
```

## lwIP threading (hardware-validation item)

lwIP is not reentrant (QNEthernet builds it `NO_SYS=1` — no internal locking).
`udp_link.cpp` serialises **every** QNEthernet call with a recursive mutex
(`NetLock`): `Ethernet.loop()` (the lwIP pump, invoked from `udp_link_service()`),
socket bind, and all socket RX (`parsePacket`/`read`) and TX (`beginPacket`/
`write`/`endPacket`). RX runs in the `net` task; TX is callable from any task.
The pump is taken in its own short `NetLock` scope, separate from the drain, so
the lock releases between pump and drain and a pending prio-3 TX can interleave;
decode + dispatch always run **unlocked** (the `NetLock` scopes wrap QNEthernet
calls only, never the handler chain / `interp_on_setpoint`'s IRQ-off publish).

> **History:** before Tier-2 item 15, `Ethernet.loop()` (and `linkState()`) ran
> *outside* the lock — a real concurrency hazard, since the prio-4 `net` task
> could pump lwIP while a prio-3 task was mid-`send_to()` (holding `NetLock`),
> both walking the same pbuf pool / UDP PCB. That pump call is now under the lock.

RX is bounded per wake by `UDP_RX_DRAIN_BUDGET` (8 frames per socket, per
`udp_link_service()` call — mirrors `can_buses.cpp`'s `CAN_RX_DRAIN_BUDGET`) so a
UDP flood cannot spin the `net` task unboundedly and starve the fault machine /
homing / diag tasks. A budget-bound drain with a frame still queued increments
`UdpStats::drain_cap_hits` (surfaced on the `[diag]` serial line as `drain_cap=`);
the backlog drains on the next tick, it is not dropped.

The robust alternative — a single net task owning all socket I/O with other
tasks enqueuing TX frames — is noted in the handoff under "Needs hardware
validation". Confirm the mutex + drain-budget approach holds under load on the
bench before relying on it (the concurrency behaviour itself is an
on-hardware-replay gap — the native harness validates lock *coverage* and the
drain *budget*, not true preemptive reentrancy).

## What to verify on the bench (per phase)

See the handoff doc's "Needs hardware validation" section. Phase 2/3 bring-up
checklist: LED blinks at 1 Hz, `ping 192.168.42.2` succeeds, the UDP echo /
heartbeat round-trips, and the serial console shows clean FreeRTOS scheduling.
