#!/usr/bin/env python3
"""Bench driver: streamed hand lane over the can-bridge (T-H1..T-H3).

Drives the skill-stack R1 bench ladder: the hand ODrive (axis 6) commanded by
the can-bridge's 500 Hz 7th interpolated lane, fed by this driver's 40 Hz v6
knot stream. Every frame goes through the REAL ``SetpointPump``
(production-in-the-loop — the host hand step gate T-H3 exercises IS this
pump), and the leg lanes are PINNED HOLDS at the legs' live encoder positions
so the six leg ODrives — CLOSED_LOOP or IDLE — see a zero-deviation no-op
throughout.

R1 (2026-09-11): there is no hand-mastery latch any more — the hand lane is
ACTIVE whenever a frame carries HAS_HAND, so this driver no longer switches
anything before streaming (the old ``--source-only`` / ``--no-source-switch``
verbs and the FW 17 ``hand_source`` settle-gate diagnosis are gone with it).
The hand deviation guard now boots ARMED (was observe-first).

Lives in tests/hardware/ (not tools/probes/) because it COMMANDS THE MOTOR —
per ``tools/probes/README.md``; the ``*_bench.py`` name keeps it out of pytest
collection. Modeled on ``teensy_setpoint_bench.py`` (the leg equivalent): same
single-owner-link discipline, same stream-then-arm ordering, same
disarm-on-fault belt.

⚠️  MOTION WARNING — the hand tracks a streamed setpoint for as long as a stage
runs. NO BALL, E-STOP IN HAND. Defence in depth, all active:
  • driver: frames built through the production pump (hand step gate 5.0 rev,
    NaN reject), hand trajectory bounded to ``[0, HAND_MOTOR_MAX_POSITION]``
    minus margin, deviation belt (``--max-dev``, per-stage default ≤ the
    firmware lead clamp 2.0; VELOCITY-COMPENSATED like the firmware residual —
    ``|cmd − (enc + vel·age)|`` — because a static compare against the
    10-45 ms-stale telemetry cache reads real latency error and would
    spuriously abort mid-stage, commanding a stop into a moving hand),
    instant disarm on fault/Ctrl-C, bounded duration, first frame within the
    stated park gate of the commanded start (any residual is walked by the
    firmware recovery slew at ≤ 1 rev/s), and the 40 Hz hold stream runs in a
    BACKGROUND thread through the ARM prompt + verify window (true
    stream-then-arm — a stalled stream at the mpc_active edge latches
    SETPOINT_STALE before the first loop frame).
  • firmware: hand lead clamp ±2.0 rev against the age-extrapolated encoder,
    vel_ff cap 300 rev/s, position clip [0, HAND_MOTOR_MAX_POSITION], hand
    overspeed E-STOP at 345 rev/s, setpoint staleness E-STOP, and the (R1:
    ARMED-by-default) ``MAX_DEVIATION_HAND_REV`` residual census on the
    ``[hand7]`` console line.

PRECONDITIONS (checked; the driver refuses to arm otherwise):
  • the ROS launch is DOWN — this driver is the SOLE owner of the UDP link;
  • the can-bridge FW aboard matches ``EXPECTED_BRIDGE_FW_VERSION`` (else the
    link is dark or version-skewed);
  • the hand ODrive ENERGISED: ``axis_state == CLOSED_LOOP`` (**checked** — at
    entry, after the ``--close-loop`` bring-up, and every tick of the run) in
    POSITION/PASSTHROUGH (**asserted, NEVER checked** — ``controller_mode`` /
    ``input_mode`` (``axis_state.h:42-43``) are never written by any firmware
    code, so the DIAGNOSTIC reports 0 forever; only ``--close-loop`` sending the
    frame establishes the mode). The streamed lane only moves an energised axis;
    an IDLE hand ignores every ``set_input_pos`` the lane puts on the wire and
    looks EXACTLY like a perfect hold (the 2026-09-03 first-sitting failure —
    the ``hold`` stage "passed" de-energised, T-H2a/b then aborted on the
    deviation belt with the encoder dead flat under a ramping command). Pass
    ``--close-loop`` to bring it up here; the driver verifies the bring-up took;
  • hand homed (encoder reference valid);
  • hand axis error-free, ``fault_state == NONE``.

Stages (one per invocation; the runbook sequences them):
  hold      T-H1: stream the captured hand position for --duration (600 s for
            the full T-H1 soak). Pass: zero motion, zero guard trips, lead
            duty 0.
  triangle  T-H2a: ±(--tri-span/2) rev around (start + span/2) at --tri-speed
            rev/s (defaults: 2.0 rev span at 0.5 rev/s), repeated for
            --duration.
            --tri-cut up|down (BUG-105) makes the stage cut its own stream
            in the middle of that ramp of cycle --tri-cut-cycle (default 2),
            the same wire behaviour as a Ctrl-C there: no frame after the cut
            frame, the heartbeat flags to DISARMED at once, no RPC. It then
            only LISTENS for TRI_CUT_SETTLE_S + TRI_CUT_DRIFT_S (the disarmed
            heartbeat keeps running, which commands nothing) and prints the
            last frame sent, the firmware's last command to the ODrive (the
            HAND_CMD_ECHO input_pos and vel_ff), the settled position and its
            drift from the bridge telemetry, the offsets against the expected
            speed / pos_gain, and any guard or latch. A cut whose worst-case
            end comes within 0.6 rev of the bottom stop (-0.10) or of
            --top-stop is refused before the bring-up.
            --tri-cut-disarm now (opt-in) also sends one DISARMED heartbeat
            straight after the cut frame instead of waiting 0-100 ms for the
            heartbeat thread, so the disarm lands on a live vel_ff; the
            report then prints the echo before and after the disarm and
            "disarm landed on a live feedforward: yes/no".
  step     T-H3a: attempt ONE hand knot --step-rev (default 6.0) past the
            pump gate mid-hold. Pass: the PUMP refuses host-side (reject
            counted, reason printed, nothing reaches the wire) and the hold
            continues unbroken.
  gap       T-H3c (run BEFORE ``hand7 arm``): hold with hand knots for
            --gap-pre s, drop the hand channel for --gap-s (legs keep
            streaming — the firmware lane must DECAY, the normative falling
            edge), then re-enter with a hand knot --gap-delta rev away
            (default +1.0). The pump's gap re-baseline accepts it as a first
            frame; the firmware Mode-1s onto it inside the ±2.0 rev lead band.
            Watch the hand: one brisk, bounded ~32 mm catch-up move is the
            expected picture. The re-entry is PROVEN, not assumed — the driver
            aborts if the firmware's hand echo has not moved within
            ``GAP_ECHO_DEADLINE_S`` of the re-entry knot (2026-09-04: a dropped
            ``hand_override`` made this stage measure a fiction, silently).
            NOTE it rides a HOLD, so it can only ever exercise the RE-ENTRY —
            the decay half is ``moving_gap``.
  moving_gap
            T-H3d (run BEFORE ``hand7 arm``): the row-14 triangle with the hand
            channel withheld for --gap-knots frames starting at --gap-at s,
            MID-RAMP — the hand moving at the full triangle speed when the
            falling edge lands — then resumed on the triangle's OWN clock (no
            override: the re-entry command is the CURRENT PLANNED position,
            which is what the unified cycle will do).
            ROOT CAUSE it exists: FW 17 shipped a NORMATIVE falling-edge rule
            (``leg_interp.cpp:686-748`` — the hand lane runs its Hermite to the
            u1 endpoint, Taylor-extrapolates ≤ MAX_EXTRAP_DT_S, then DECAYS the
            velocity to zero over EXTRAP_DECAY_DT_S, all off its OWN knot
            clock) and that rule has NEVER been observed on hardware: the
            ``gap`` stage rides a Hold, so on 2026-09-04 the hand was at REST
            when the gap opened (max |vel| 0.073 rev/s, 6.6 µm of encoder span
            — it measured nothing). The unified cycle fires that falling edge
            once per throw-catch, so a gap taken WHILE THE HAND IS MOVING is
            normal operating behaviour, not an edge case.
            The stage evaluates five pass criteria itself and prints them (see
            ``evaluate_moving_gap``); the headline is a THREE-WAY discriminator
            on how far the firmware's own target coasted past its last knot —
            DECAY (the normative v·0.105 rev), HOLD-AT-ENDPOINT (v·SEG_T, the
            forbidden mode the rule is written against) or NO WIND-DOWN (v·gap)
            — which no earlier stage could separate.

  stroke_cut
            BUG-55 bench-hand rung (FW >= 38; NO BALL): the FW 37 Hand C1 stop
            on the bench Hand. Unlike every stage above it streams v8
            HAS_SCHED frames (full knot set + knot_epoch_us, stamped one knot
            ahead), so they play on the SCHEDULED lane FW 37 changed. The
            older stages' frames ride the legacy FW 17 ladder and never reach
            that code. It streams a SCALED stroke, a jerk-limited C2 S-curve
            from the parked position up to --stroke-top (8.5) at
            --stroke-peak-vel (70 rev/s) and --stroke-accel (default 800
            rev/s^2, cap 3000: the bench drive limits are 70 A soft / 80 A
            hard and a ~1640 rev/s^2 run-up measured 13 A mean / 19 A
            transient on 2026-11-11; the production Hand runs 150-190 rev/s
            and 4500 rev/s^2). It then CUTS the hand channel
            after the first frame whose span-2 cubic, continued to cover end
            + 6 ms (the FW 37 decision instant), moves faster than
            --cut-at-vel (55) upward. From there the frames are leg-only, so
            the legs keep the stream alive while the Hand group runs out its
            cover. --cut-mode downstroke (cut while moving down fast) and
            slow (peak 40 < 50 rev/s, the full 20 ms grace then the C2 stop)
            are the two controls. Before arming, the driver prints the cut
            frame and the modelled stop, computed with the firmware twin's own
            functions (hand_stroke_cut.py). It refuses a stroke whose
            modelled stop anywhere comes within 1 rev of the 10.501 clip (or of
            --top-stop, the bench's own top stop, when lower), a bridge
            below FW 38 and a bridge that is not TIME_SYNCED (it waits up to
            35 s for the sync first). The plan is built and checked from
            the baseline position BEFORE the hand bring-up, so a refused
            stroke leaves the Hand as found (nothing is commanded); it is
            re-checked after the bring-up, and a refusal that only appears
            there leaves the Hand ENERGISED and holding. The S1-S5 verdicts, counter deltas and plan lines are
            saved beside the CSV as <csv stem>_report.json. During
            the cut window the belt compares against the MODELLED firmware
            stop with --cut-max-dev (1.9), because the bench drive lags a
            4500 rev/s^2 stop. After the stop: 0.6 s of settle, recorded at
            the full telemetry and echo rate, then the one-line verdict (S1
            commanded stop vs model, S2 sched_hand_c1_stops delta, S3
            sched_stops delta, S4 no guard trip or latch, S5 settled within
            150 ms). Then a CONTINUOUS resume AT the echoed hold and a
            gentle return to the start, so --repeat N runs in one armed
            stream and every disarm happens from a hold. The bridge does not
            flush vel_ff on a disarm, so a disarm while moving would leave
            the Hand at input_pos + vel_ff/pos_gain. --repeat takes any
            positive count: the stage stops by itself at the first brake
            that is not PASS (after that run's return), the first fault or
            belt abort and the first sched_refused > 0, prints a progress
            line per run with the drive's temperatures, and always ends with
            a TALLY line (N of M brakes flown, all PASS, or where it stopped).

Recovery utility (no streaming, no arm):
  --clear-errors   send CLEAR_ERRORS (all axes) and wait for fault_state NONE —
            the recovery verb after a latched guard E-STOP (SETPOINT_STALE /
            MAX_DEVIATION). The next re-arm's output-enable edge runs the
            firmware recovery slew (bounded walk-back, ≤ 1 rev/s). The R1 hand
            deviation guard boots ARMED, so the first cold gap re-entry that
            passes the 5 rev pump gate but exceeds the 2.5 rev
            MAX_DEVIATION_HAND_REV band is expected to trip it — the runbook's
            cold-trip row, reachable live via ``--stage gap --trip-guard
            --gap-delta 3.0`` (R2; see --trip-guard below); recover with
            --clear-errors.

  --trip-guard     (gap stage only) opt-in that lifts the --gap-delta and
            --max-dev caps TOGETHER so the ARMED MAX_DEVIATION_HAND_REV E-STOP
            can be tripped LIVE instead of only per-commit
            (tests/firmware/native/test_fault_machine.cpp). Requires
            2.6 <= |--gap-delta| <= 3.5 (a re-entry inside the 2.5 rev band
            cannot trip the guard; the upper bound keeps the catch-up
            bounded) and sets the belt (--max-dev) to |--gap-delta| + 1.0 by
            default — ABOVE the firmware band, so it only catches a guard
            that failed to fire; an explicit --max-dev below
            |--gap-delta| + 0.5 is refused. Prints the expected outcome
            before commanding the re-entry, and reports PASS on a firmware
            fault / FAIL naming the band if the belt catches it instead.
            Without this flag the driver's behaviour is byte-identical to
            before it existed.

Instruments: the driver also subscribes CacheDiag (0x91) and logs a 1 Hz
windowed ``enc_frames`` deficit CSV beside the stage CSV (the headroom
runbook's row-21 recipe) — T-H1's drop-episode criterion reads it.

Usage (from the repo root; every streaming stage wants --close-loop unless the
hand is ALREADY in CLOSED_LOOP — with the launch down nothing else energises it):
    source ~/Desktop/PDJ_venv/venv/bin/activate
    python tests/hardware/hand_stream_bench.py --stage hold --duration 600 --close-loop
    python tests/hardware/hand_stream_bench.py --stage triangle --duration 60 --close-loop
    python tests/hardware/hand_stream_bench.py --stage triangle --tri-span 4 --tri-speed 10 --tri-cut up --close-loop
    python tests/hardware/hand_stream_bench.py --stage triangle --tri-span 6 --tri-speed 20 --tri-cut down --close-loop
    python tests/hardware/hand_stream_bench.py --stage step --close-loop
    python tests/hardware/hand_stream_bench.py --stage gap --close-loop
    python tests/hardware/hand_stream_bench.py --stage gap --trip-guard --gap-delta 3.0 --close-loop
    python tests/hardware/hand_stream_bench.py --stage moving_gap --duration 10 --close-loop
    python tests/hardware/hand_stream_bench.py --stage stroke_cut --close-loop --repeat 3
    python tests/hardware/hand_stream_bench.py --stage stroke_cut --close-loop --top-stop 10.4 --repeat 150 --stroke-peak-vel 108 --cut-at-vel 103 --stroke-accel 2300 --stroke-top 8.3
    python tests/hardware/hand_stream_bench.py --stage stroke_cut --cut-mode downstroke --close-loop
    python tests/hardware/hand_stream_bench.py --stage stroke_cut --cut-mode slow --close-loop
    python tests/hardware/hand_stream_bench.py --stage stall
    python tests/hardware/hand_stream_bench.py --clear-errors

``--stage stall`` (BUG-123, can-bridge FW 48) proves the Hand stall guard on the BENCH
Hand: Hand homed, IDLE and parked at 0.3-0.7 rev; it lowers the drive's current limit to
45 A, shifts the encoder frame so the lane can command past the bottom stop, closes the
loop itself, ramps the Hand into the stop at 1 rev/s and times the guard's IDLE. Its
reasoning, bounds and refusals are in ``hand_stall_stage.py``; it does not clear the
latch (``--clear-errors``, then re-home).
"""
import argparse
import csv
import datetime
import os
import sys
import threading
import time

# LIVE tree first (incl. ros_ws/src — the installed colcon copy of
# jugglebot.hardware_config can lag the generated keys this driver needs).
# Derived from __file__ (never hardcoded) so this runs correctly from any
# worktree, not only the main checkout.
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (_REPO_ROOT, os.path.join(_REPO_ROOT, "ros_ws", "src", "jugglebot")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
from teensy_link import (  # noqa: E402
    TeensyLinkClient, RpcClient, RpcServer, TimeOfDayServer, MsgType,
    Telemetry, Diagnostic, HandCmdEcho, HeartbeatT2J, BridgeIdentity,
    CacheDiag, RpcMethod, RpcStatus, FaultState, RpcError,
)
from teensy_link.rpc import RpcTimeout  # noqa: E402
from teensy_link import protocol as p  # noqa: E402
from teensy_link import rpc_args  # noqa: E402
from teensy_link.setpoint_pump import SetpointPump, FLAG_HAS_SCHED  # noqa: E402
import jugglebot.hardware_config as hw  # noqa: E402
import jugglebot.protocol_config as pc  # noqa: E402
# stroke_cut's pure half (profile, cut selection, the twin-based stop model,
# refusals, verdict). Same directory; tests/hardware is on sys.path when this
# runs as a script and when tests import it.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hand_stroke_cut as SC  # noqa: E402
import hand_stall_stage as ST  # noqa: E402

TEENSY_IP = "192.168.42.2"
HAND = int(p.NUM_LEGS)                    # axis 6
CLOSED_LOOP = 8
SETPOINT_HZ = 40.0
SEG_T = 0.025                             # SEGMENT_T_S — knot cadence
HAND_MAX_POS = float(hw.GEOM_HAND_MOTOR_HARD_STOP_REVS)   # 10.701, the metal (FW 18, 2026-09-08)
HAND_MARGIN = 0.2                         # driver keeps commands this far off the metal
ARM_VERIFY_GRACE_S = 0.7
DIAG_WAIT_S = 2.5                         # TWO forced-refresh opportunities + margin.
# The firmware's forced refresh is an AND of two INDEPENDENT clocks
# (telemetry.cpp:676-678): (now − last_sent_us >= DIAG_FORCE_PERIOD_US) && (slot
# == i·slots_per_axis). When the elapsed measurement lands just under 1 000 000 µs
# at axis 6's slot 84 the send is VETOED and the next opportunity is a whole
# second later — so the worst-case quiescent inter-diagnostic interval is ~2 s,
# not ~1 s. A 1.5 s wait would fail closed on a HEALTHY link; 2.5 s covers two
# opportunities plus margin. See _wait_hand_diag.
BRINGUP_VERIFY_S = 3.0                    # post---close-loop CLOSED_LOOP poll (leg bench's 3.0)
DISARM_VERIFY_S = 1.0           # FW 52: the bridge's Armed bit must clear before a re-zero
_T2J_FLAG_TIME_SYNCED = 0x1               # HeartbeatT2J flags bit 0
_T2J_FLAG_MPC_ACTIVE = 0x8
# Bit 6 (HAND_SOURCE_STREAMED, the FW 17 hand-mastery latch) was retired at
# PROTOCOL_VERSION 7 (2026-09-11, skill-stack R1) — there is no latch to read;
# the hand lane is active whenever a frame carries HAS_HAND.
MM_PER_REV = float(hw.GEOM_HAND_MM_PER_REV)   # 32.567 mm per hand rev (two owner readings)
ENC_BROADCAST_HZ = 100.0                  # ODrive get_encoder_estimate cadence (row-21 recipe)
CD_EPISODE_DEFICIT = -20.0                # headroom runbook row 21: a window past −20 = episode

# ── The gap stage's re-entry proof (2026-09-04 fix) ──────────────────────────
# ROOT CAUSE this pair exists for: the gap stage cannot tell "the hand tracked
# the re-entry" from "the re-entry was never sent" — both look like a flat
# encoder under a CSV that logs the displacement, and the phantom's deviation is
# exactly |gap_delta| while the stage's own belt is |gap_delta| + 0.5, so the
# silent case sits UNDER every other bar in the loop and passes. Under STREAMED
# the echo re-sources from axes[6].target_pos_rev and is emitted only when the
# interp actually TXed (telemetry.cpp:250-281), so a re-entry that reached the
# wire MUST move it: the stage asserts its premise instead of assuming it.
#   MOVE: the gap stage rides a Hold, so the lane has zero velocity when the
#     gap's decay ends and the pre-re-entry echo is STATIC by construction
#     (2026-09-04: bit-identical 0.00018 rev for all 1200 rows). 0.05 rev
#     (≈ 1.6 mm) is 5 % of the default 1.0 rev re-entry — unmissable if the knot
#     reached the firmware, unreachable if it did not.
#   DEADLINE: uplink ≤ ~1.5 ms (RTT 1-3 ms on this link) + the firmware Mode-1s
#     onto the re-entry over ONE knot (SEG_T 25 ms), with the first 500 Hz tick
#     after arrival (≤ 2 ms) already moving the target + one telemetry tick to
#     emit the echo (TELEM_RATE_HZ 100 ⇒ ≤ 10 ms) + downlink ≤ ~1.5 ms ≈ 40 ms
#     honest worst case. 0.25 s is ten knots — ~6× that — so the check can only
#     fire on a re-entry that never happened, never on a slow one.
GAP_ECHO_MOVE_REV = 0.05
GAP_ECHO_DEADLINE_S = 0.25

# ── The firmware hand lane's wind-down ladder (the moving_gap stage's model) ──
# MIRRORED CONSTANTS, pinned against the firmware header by
# tests/teensy_link/test_hand_stream_bench_gap.py (the mirrored-constant idiom
# the pump's DEFAULT_TORQUE_WIRE_SCALE uses). They are NOT in the generated
# config — canbridge_config.h is their only source — and the moving_gap stage's
# whole verdict is arithmetic on them, so a silent firmware edit must break a
# test rather than a sitting.
MAX_EXTRAP_DT_S = 0.05            # canbridge_config.h MAX_EXTRAP_DT_S
EXTRAP_DECAY_DT_S = 0.06          # canbridge_config.h EXTRAP_DECAY_DT_S
# Total time from the last hand-bearing knot to a FROZEN, zero-velocity hand
# target: Mode 1 runs the Hermite to the u1 endpoint (SEG_T), Mode 2 Taylors
# from it (MAX_EXTRAP_DT_S), Mode 3 decays the velocity linearly to zero
# (EXTRAP_DECAY_DT_S) — leg_interp.cpp:701-748. 0.135 s.
HAND_WINDDOWN_S = SEG_T + MAX_EXTRAP_DT_S + EXTRAP_DECAY_DT_S
# Coast the hand lane's own target travels past the last knot's u0 once the
# wind-down completes, per rev/s of knot velocity, with accel == jerk == 0 (the
# pump hard-zeroes accel[6] ALWAYS and the firmware's jerk EMA over a constant
# accel is therefore identically 0, so this is exact, not approximate):
#   SEG_T (Hermite, exactly linear for a constant-velocity ramp)
# + MAX_EXTRAP_DT_S (Taylor with a = 0 ⇒ still constant velocity)
# + EXTRAP_DECAY_DT_S/2 (the linear velocity ramp's area)
# = 0.105 s worth of travel. THE prediction row 17b tests.
HAND_COAST_S = SEG_T + MAX_EXTRAP_DT_S + 0.5 * EXTRAP_DECAY_DT_S

# ── The hand guard band --trip-guard reasons about ───────────────────────────
# MIRRORED CONSTANTS (canbridge_config.h), same idiom as MAX_EXTRAP_DT_S above
# and pinned against the firmware header by the same test file, so a silent
# firmware edit breaks a test rather than mis-sizing --trip-guard's bounds.
MAX_DEVIATION_HAND_REV = 2.5      # canbridge_config.h — E-STOP, ARMED since R1
MAX_LEAD_HAND_REV = 2.0           # canbridge_config.h — silent lead clamp


def evaluate_trip_guard(tripped, fault_name=None):
    """Pure verdict for --trip-guard. PURE — no I/O.

    The belt is deliberately set ABOVE the firmware band (see --trip-guard's
    --max-dev derivation), so a firmware fault IS the expected, PASSing
    outcome, and reaching the belt without one means the ARMED
    MAX_DEVIATION_HAND_REV guard failed to fire — a FAIL that names the band
    rather than a bare abort.
    """
    if tripped:
        return {'verdict': 'PASS',
                'detail': (f'firmware fault {fault_name} — the ARMED '
                           f'MAX_DEVIATION_HAND_REV ({MAX_DEVIATION_HAND_REV} rev) '
                           f'guard fired as expected; recover with --clear-errors')}
    return {'verdict': 'FAIL',
            'detail': (f'no firmware fault before the driver belt caught it — '
                       f'the {MAX_DEVIATION_HAND_REV} rev MAX_DEVIATION_HAND_REV '
                       f'guard did not fire')}


# Per-stage deviation-belt defaults (rev), used when --max-dev is not given.
# Derivation (2026-09-02 review fix — the belt is velocity-compensated,
# |cmd − (enc + vel·age)|, so encoder AGE no longer contributes):
#   (triangle: speed-derived since 2026-11-21, see tri_belt_default; the
#   'triangle' entry below is no longer read by main())
#   hold/triangle/step: motion ≤ 0.5 rev/s ⇒ every latency term ≤ ~0.01 rev —
#     a tight 0.5 rev static-ish belt holds.
#   gap: the sanctioned re-entry catch-up is itself ≈ |--gap-delta| of honest
#     deviation, so the default widens to |gap_delta| + 0.5 (≤ the 2.0 cap).
#   moving_gap: the belt's reference is the FIRMWARE'S OWN decayed target
#     during the withheld window (not the planned triangle, which the driver is
#     deliberately not sending), so the honest residual there is the same
#     tracking error the triangle sees. 0.5 rev holds — and it stays honest even
#     if the decay model under test is WRONG: the widest disagreement the three
#     candidate lane behaviours can produce at the shipped defaults is
#     v·(gap − SEG_T) = 0.5 × 0.225 = 0.113 rev, a fifth of the belt, so a
#     falsified prediction is reported by the criteria rather than aborted by
#     the belt. (Rejecting the alternative: belting against the planned triangle
#     would bake the 0.0725 rev of SANCTIONED divergence into every gap tick.)
#   stroke_cut: the scaled stroke runs at up to 70 rev/s and 800 rev/s^2 by
#     default (cap 3000; bench drive limits 70 A soft / 80 A hard); the
#     velocity-compensated residual there is
#     the drive's real tracking lag (2026-09-04 robot strokes: 0.54-1.23 rev at
#     ~95 rev/s). 1.5 rev keeps the belt under the 2.0 lead clamp and the 2.5
#     guard. Inside the cut window --cut-max-dev (1.9) applies instead, against
#     the MODELLED firmware stop, not the plan.
_MAX_DEV_DEFAULT = {'hold': 0.5, 'triangle': 0.5, 'step': 0.5,
                    'moving_gap': 0.5, 'stroke_cut': 1.5}

_lock = threading.Lock()
_cache = {"telem": None, "telem_mono": 0.0, "diag": {}, "hb": None,
          "ident": None, "echo": None, "cd_prev": None, "cd_rows": [],
          # stroke_cut's full-rate recorder: (wall s, rev) per telemetry frame
          # and per HAND_CMD_ECHO while a cut window is open, None otherwise.
          # The 40 Hz loop would sample the stop's peak 25 ms apart.
          "rec": None,
          # BUG-41 native-rate iq recorder: a list of per-Diagnostic tuples
          # (see _on_diag) while a stage is running, None otherwise; iq_t0 is
          # the wall instant the stage CSV's t column is zeroed at.
          "iqrec": None, "iq_t0": None}


IQ_COLUMNS = ["t", "seq", "iq_measured", "iq_setpoint", "axis_state",
              "pos_rev", "vel_rps", "tel_t_teensy_us", "repeat"]


def _iq_begin(t0_wall):
    """Open the iq recorder at the wall instant the stage CSV's t is zeroed."""
    with _lock:
        _cache["iq_t0"] = float(t0_wall)
        _cache["iqrec"] = []


def _iq_take():
    """Close the recorder, return (rows, t0) or ([], None)."""
    with _lock:
        rows = _cache["iqrec"] or []
        t0 = _cache["iq_t0"]
        _cache["iqrec"] = None
    return rows, t0


def iq_sidecar_path(csv_path):
    """<csv stem>_iq.csv beside the stage CSV."""
    stem = csv_path[:-4] if str(csv_path).endswith(".csv") else str(csv_path)
    return stem + "_iq.csv"


def write_iq_sidecar(path, rows, t0):
    """One row per received Hand Diagnostic frame, t = receive wall - t0 (the
    main CSV's zero), written AFTER the stage. ``repeat`` is 1 when both
    currents equal the previous row's (the firmware re-sent a cached sample),
    so a fit can drop it. Returns the median / p90 / count of the frame period
    in seconds (None, None, n when fewer than two rows)."""
    ts = []
    prev = None
    with open(path, "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(IQ_COLUMNS)
        for (t_rx, seq, iqm, iqs, st, pos, vel, t_us) in rows:
            t = t_rx - t0
            rep = 1 if prev == (iqm, iqs) else 0
            prev = (iqm, iqs)
            ts.append(t)
            wr.writerow([f"{t:.4f}", seq, f"{iqm:.4f}", f"{iqs:.4f}", st,
                         "" if pos is None else f"{pos:.5f}",
                         "" if vel is None else f"{vel:.3f}",
                         "" if t_us is None else t_us, rep])
    gaps = sorted(b - a for a, b in zip(ts, ts[1:]))
    if not gaps:
        return None, None, len(ts)
    return gaps[len(gaps) // 2], gaps[int(0.9 * (len(gaps) - 1))], len(ts)


def iq_sidecar_line(path, med, p90, n):
    if med is None:
        return f"iq csv: {path} ({n} frame(s); too few for a period)"
    return (f"iq csv: {path} ({n} Hand Diagnostic frames, median period "
            f"{med * 1e3:.1f} ms, p90 {p90 * 1e3:.1f} ms; the bridge sends one only "
            f"when iq_setpoint moves > 0.5 A or at 1 Hz, so a flat stretch is sparse)")


def _on_telem(mt, seq, payload, addr):
    tm = Telemetry.unpack(payload)
    with _lock:
        _cache["telem"] = tm
        _cache["telem_mono"] = time.monotonic()   # receive stamp → belt age
        rec = _cache["rec"]
        if rec is not None:
            rec["enc"].append((time.time(), float(tm.pos_rev[HAND])))


def _on_diag(mt, seq, payload, addr):
    d = Diagnostic.unpack(payload)
    t_rx = time.time()      # host receive wall clock: the main CSV's clock
    with _lock:
        _cache["diag"][int(d.axis_id)] = d
        # BUG-41 native-rate recorder: ONE tuple append per Hand Diagnostic
        # frame, on this RX thread, under the lock the line above already holds.
        # No file I/O and no extra thread; the 40 Hz send loop never sees it.
        rec = _cache["iqrec"]
        if rec is not None and int(d.axis_id) == HAND:
            tm = _cache["telem"]
            rec.append((t_rx, int(seq), float(d.iq_measured),
                        float(d.iq_setpoint), int(d.axis_state),
                        None if tm is None else float(tm.pos_rev[HAND]),
                        None if tm is None else float(tm.vel_rps[HAND]),
                        None if tm is None else int(tm.t_teensy_us)))


def _on_hb(mt, seq, payload, addr):
    with _lock:
        _cache["hb"] = HeartbeatT2J.unpack(payload)


def _on_ident(mt, seq, payload, addr):
    with _lock:
        _cache["ident"] = BridgeIdentity.unpack(payload)


def _on_echo(mt, seq, payload, addr):
    # HAND_CMD_ECHO: under STREAMED the bridge re-sources this from
    # axes[6].target_* — i.e. the firmware's OWN reconstructed command, the
    # datum the stroke stage's reconstruction-error report compares against.
    # t_bridge_us is KEPT (2026-09-02 review fix): it is the bridge's WALL
    # stamp, which the driver's own TimeOfDayServer disciplines to Jetson
    # time.time() — the stroke stage evaluates the analytic AT that stamp
    # (time-aligned) instead of at NOW, removing the 30-100 mm latency smear
    # a NOW-comparison bakes in at stroke speed. Since the 2026-09-03 audit
    # fix the firmware age-corrects that stamp to the interp tick that WROTE
    # the echoed bytes (not the telemetry emit), so the residual error left
    # in the reconstruction read is wall-sync noise only.
    # The third element (vel_ff in rev/s, rpc_args.decode_hand_cmd_echo's
    # scale) is read only by the triangle --tri-cut report (BUG-105): it is the
    # velocity feedforward the ODrive was last given. Every other reader uses
    # echo[0] / echo[1] and is unchanged.
    e = HandCmdEcho.unpack(payload)
    pos, vel_ff, _tor = rpc_args.decode_hand_cmd_echo(
        e.data, float(pc.INPUT_SCALE_HAND_VEL), float(pc.INPUT_SCALE_HAND_TOR))
    with _lock:
        _cache["echo"] = (int(e.t_bridge_us), float(pos), float(vel_ff))
        # receive stamp: the triangle's arm-edge hand-back reads only an echo
        # that arrived after the arm (see RECOVER_SLEW_*)
        _cache["echo_mono"] = time.monotonic()
        rec = _cache["rec"]
        if rec is not None:
            rec["echo"].append((int(e.t_bridge_us) * 1e-6, float(pos)))


def _on_cachediag(mt, seq, payload, addr):
    # CacheDiag 0x91, 1 Hz: windowed per-axis enc_frames deltas → the headroom
    # runbook row-21 deficit (Δenc_frames_i − 100 × window_us/1e6). This is
    # T-H1's drop-episode instrument (2026-09-02 review fix: the criterion was
    # unmeasurable — nothing subscribed 0x91 with the launch down).
    d = CacheDiag.unpack(payload)
    with _lock:
        prev = _cache["cd_prev"]
        _cache["cd_prev"] = d
        if prev is None:
            return
        expect = ENC_BROADCAST_HZ * (float(d.window_us) / 1e6)
        deltas = [int(d.enc_frames[i]) - int(prev.enc_frames[i]) for i in range(7)]
        deficits = [(deltas[i] - expect) if (d.seen_mask >> i) & 1 else None
                    for i in range(7)]
        # t_local_us rides along (2026-09-04): the `t` column is the DRIVER's
        # monotonic arrival stamp, which carries UDP delivery smear, so a
        # cachediag row cannot be placed on the bridge's own timebase — the one
        # the stage CSV's echoes are stamped in. Carrying the frame's own stamp
        # makes a drop episode alignable against the stroke it belongs to.
        _cache["cd_rows"].append(
            (time.monotonic(), int(d.window_us), int(d.samples), deficits,
             int(d.rx_depth_hwm_jb), int(d.rx_cap_hits_jb), int(d.t_local_us)))


def _telem():
    with _lock:
        return _cache["telem"]


def _telem_with_age():
    """(Telemetry, receive-age seconds) — the velocity-compensated belt's pair."""
    with _lock:
        tm = _cache["telem"]
        mono = _cache["telem_mono"]
    if tm is None:
        return None, 0.0
    return tm, max(0.0, time.monotonic() - mono)


def _hand_pos():
    tm = _telem()
    return None if tm is None else float(tm.pos_rev[HAND])


def _hb():
    with _lock:
        return _cache["hb"]


def _fault():
    hb = _hb()
    return None if hb is None else int(hb.fault_state)


def _fault_name(fs):
    try:
        return FaultState(fs).name
    except ValueError:
        return str(fs)


def _hand_diag():
    """The cached axis-6 DIAGNOSTIC, read UNDER ``_lock`` — the leg bench's
    ``axis_diag()`` (teensy_setpoint_bench.py:129-131). Returns None until one
    has arrived; the caches are written from the client's RX thread, so a
    lock-free ``_cache["diag"].get(...)`` is the odd one out in this file."""
    with _lock:
        return _cache["diag"].get(HAND)


def _wait_hand_diag(timeout_s=DIAG_WAIT_S):
    """Bounded wait for an axis-6 DIAGNOSTIC (returns it, or None on timeout).

    The cache being EMPTY is normal for up to a second and says NOTHING about
    the axis: the firmware emits a Diagnostic on-change, or on a staggered
    ~1 Hz forced refresh (``telemetry.cpp`` send-slot 84 for axis 6), and a
    quiescent IDLE hand changes nothing. The startup wait loop only waits for
    TELEMETRY + BRIDGE_IDENTITY, so whether a diagnostic has landed by the time
    the preconditions are checked is a coin flip — which is precisely how the
    2026-09-03 sitting ran a whole ladder against a de-energised hand, one run
    printing ``axis_state=?`` and the next ``axis_state=1``. Waiting long enough
    to cover TWO forced-refresh opportunities plus margin (``DIAG_WAIT_S``, and
    see its derivation: the refresh is an AND of two independent clocks, so a
    vetoed slot pushes the next send a whole second out) is what turns that gate
    from a coin flip into a verdict."""
    deadline = time.time() + float(timeout_s)
    while True:
        d = _hand_diag()
        if d is not None:
            return d
        if time.time() >= deadline:
            return None
        time.sleep(0.05)


def _fw_version():
    with _lock:
        bi = _cache["ident"]
    return None if bi is None else int(bi.fw_version)


# ── Stage trajectories: (pos_rev, vel_rps) at t seconds after stage start ─────

class Hold:
    def __init__(self, start_rev):
        self.p0 = float(start_rev)

    def sample(self, t):
        return self.p0, 0.0


class Triangle:
    """start → start+span → start at ±speed, repeating. C0, with the bounded
    velocity steps at the vertices absorbed exactly the way a 40 Hz replan is."""

    def __init__(self, start_rev, span_rev, speed_rps):
        self.p0 = float(start_rev)
        self.span = float(span_rev)
        self.v = float(speed_rps)
        self.period = 2.0 * self.span / self.v

    def sample(self, t):
        ph = t % self.period
        half = self.period / 2.0
        if ph < half:
            return self.p0 + self.v * ph, self.v
        return self.p0 + self.span - self.v * (ph - half), -self.v


# ── The arm-edge hand-back (2026-11-21; the 2026-11-20 10 rev/s triangle aborts)
# MIRRORED CONSTANTS (canbridge_config.h RECOVER_SLEW_*), pinned against the
# header by tests/teensy_link/test_hand_stream_bench_tri_cut.py. Every
# output-enable edge, and the arm is one, starts the firmware's recovery slew
# on the Hand lane (leg_interp.cpp, "Hand lane slews on its OWN flag"): the
# Hand's command starts at the encoder captured at the edge and walks toward
# the lane's target at 5 rev/s^2 up to 1 rev/s, and the lane is handed back
# only once the walk is within 0.002 rev of the target. The triangle stage
# used to start its clock at the arm, moving at --tri-speed from its first
# frame (and its pre-arm "hold" was frame(0.0), a knot moving at --tri-speed).
# Above 1 rev/s the target recedes faster than the slew can follow, so the
# slew NEVER hands back, the Hand crawls on the slew, and the deviation belt
# sees the plan run away at the triangle speed: 0.5 rev about 50 ms in at
# 10 rev/s. That is every one of the 16 attempts of 2026-11-20 23:37-23:42
# (temp/logs/hand_stream_triangle_20261120_23*.csv): cmd_rev steps 0.25 rev
# per row from row 0, enc_rev is flat, and echo_rev is the slew's own
# 2.5 t^2 parabola (+0.006, +0.012, +0.025 rev above start at ~50, 70, 100 ms
# after the edge). The belt was right to fire. So the triangle stage now
# streams a TRUE hold (v = 0) at its start position from before the arm and
# starts the triangle clock only when the firmware's echo, received after the
# arm, sits within RECOVER_SLEW_DONE_EPS_REV of that position.
RECOVER_SLEW_VEL_RPS = 1.0        # canbridge_config.h
RECOVER_SLEW_ACCEL_RPS2 = 5.0     # canbridge_config.h
RECOVER_SLEW_DONE_EPS_REV = 0.002  # canbridge_config.h
# The slew covers an edge offset d in sqrt(2 d / 5) s up to d = 0.1 rev and in
# 0.2 + (d - 0.1) s beyond it. Under the true hold, d is the closed-loop hold
# error at the arm (<= 0.02 rev on 2026-11-20, about 0.09 s of slew), so:
TRI_HANDBACK_MIN_S = 0.3   # never start sooner (covers d <= 0.2 rev unconfirmed)
TRI_HANDBACK_MAX_S = 1.5   # covers d <= 1.4 rev; past it a fresh echo still off
                           # the start ABORTS, and no fresh echo at all starts
                           # the clock here on the slew law alone (said aloud)


class HoldThenTriangle:
    """A true hold at ``p0`` (velocity 0) until ``t0`` is set, then ``inner``
    on its own clock from ``t0``. ``t0`` is set by the stage loop at the
    arm-edge hand-back (see RECOVER_SLEW_* above), so every knot before it,
    the pre-arm hold stream included, is stationary."""

    def __init__(self, p0, inner):
        self.p0 = float(p0)
        self.inner = inner
        self.t0 = None

    def sample(self, t):
        if self.t0 is None or t < self.t0:
            return self.p0, 0.0
        return self.inner.sample(t - self.t0)


def tri_handback_step(t, start_rev, echo, echo_fresh):
    """The hand-back decision for one loop tick, PURE.

    Returns 'wait', 'go', 'go_unconfirmed' or 'abort'. ``echo`` is the cached
    (t_us, pos, vel_ff) or None; ``echo_fresh`` says it was received after the
    arm was verified (an echo from before the edge proves nothing)."""
    if t < TRI_HANDBACK_MIN_S:
        return 'wait'
    if echo is not None and echo_fresh:
        if abs(float(echo[1]) - float(start_rev)) <= RECOVER_SLEW_DONE_EPS_REV:
            return 'go'
        return 'abort' if t >= TRI_HANDBACK_MAX_S else 'wait'
    return 'go_unconfirmed' if t >= TRI_HANDBACK_MAX_S else 'wait'


# The triangle's deviation belt default, speed-derived (2026-11-21). The old
# flat 0.5 rev was derived for motion <= 0.5 rev/s (see _MAX_DEV_DEFAULT) and
# the 10 and 20 rev/s triangles of b99dd3a5 sit outside that derivation.
#   v / pos_gain: the ODrive's position-loop lag if the velocity feedforward
#     contributed NOTHING (pos_gain 35: 28.6 ms of travel), an upper bound on
#     the steady tracking lag; the robot strokes of 2026-09-04 measured 6-13 ms
#     (0.54-1.23 rev at ~95 rev/s). A first-order lag of a triangle never
#     exceeds v * tau, the corners included.
#   0.5 rev floor: the old belt, kept whole, absorbs what the lag term does
#     not: the firmware's Hermite rounding of a vertex (v * SEG_T / 4, 0.125
#     rev at 20 rev/s), the encoder age extrapolation across a reversal, and
#     the start's velocity step (half of every vertex's 2v step).
# 0.5 rev/s: 0.514 rev (was 0.5); 10 rev/s: 0.786; 20 rev/s: 1.071. Past
# MAX_LEAD_HAND_REV (2.0, at ~52 rev/s) the stage refuses unless --max-dev
# is given. --max-dev still overrides the default.
TRI_BELT_FLOOR_REV = 0.5


def tri_belt_default(speed_rps, pos_gain):
    return TRI_BELT_FLOOR_REV + abs(float(speed_rps)) / float(pos_gain)


def triangle_envelope_refusal(start_rev, span_rev):
    """The row-14 triangle's envelope check (shared by triangle and moving_gap).

    PURE. Returns the refusal text, or None when ``start + span`` stays inside
    ``HAND_MAX_POS - HAND_MARGIN``. Called twice by the driver: BEFORE the hand
    bring-up (from a fresh position read, baseline as fallback, so a refusal
    leaves the Hand as found) and again AFTER it (the position can move on
    bring-up: an IDLE drive at the bottom stop read 0.4855 rev afterwards on
    2026-11-11).
    """
    if start_rev + span_rev > HAND_MAX_POS - HAND_MARGIN:
        return (f"triangle would reach {start_rev + span_rev:.2f} rev (> "
                f"{HAND_MAX_POS - HAND_MARGIN:.2f}). Park lower.")
    return None


# ── triangle --tri-cut (BUG-105): the stage cuts its own stream mid-ramp ─────
# What Ctrl-C does on this stage, and therefore what the automated cut does:
# the KeyboardInterrupt leaves the 40 Hz loop wherever it lands (almost always
# in the sleep after a frame was sent), main()'s ``finally`` sets the heartbeat
# flags to 0 (DISARMED: the firmware gates the Hand's output off on the next
# 10 Hz heartbeat, sending no flush frame), sleeps 0.2 s and stops the client.
# Nothing else goes on the wire: no further SETPOINT, no RPC. The automated cut
# breaks out of the loop straight after the frame sent at the cut instant and
# makes the same one call, set_heartbeat_flags(0). It then waits
# TRI_CUT_SETTLE_S + TRI_CUT_DRIFT_S reading the bridge's telemetry cache
# (receive-only) before the same rpc.close() and client.stop(): the only
# difference on the wire is that the DISARMED heartbeat (and the TimeOfDay
# answers this process gives) run for those seconds instead of 0.2 s. With
# the guard already DISABLED, a longer disarmed heartbeat commands nothing:
# fault_machine.cpp gates output on mpc_active, and the later link loss only
# changes the reported fault_state to LINK_LOST.
TRI_CUT_BOTTOM_STOP_REV = -0.10   # bench_hand_frame_bench.py home: the bottom-stop reference
TRI_CUT_STOP_MARGIN_REV = 0.6     # the Sitting rule: a cut must end this far off a stop
TRI_CUT_SETTLE_S = 1.0            # disarm -> first settled sample (the loop settles in ~0.1 s)
TRI_CUT_DRIFT_S = 1.0             # settled samples: their mean is the settled position,
                                  # their max - min the drift
TRI_CUT_FRESH_S = 0.25            # a telemetry sample older than this is not a reading


def tri_cut_time(span_rev, speed_rps, direction, cycle):
    """Stage time of the cut: the middle of the chosen ramp of triangle cycle
    ``cycle`` (1-based). The up ramp runs over [0, P/2) of each period P and
    the down ramp over [P/2, P), so mid-ramp is P/4 or 3P/4: the Hand is at
    full speed and span/2 from either turning point."""
    period = 2.0 * float(span_rev) / float(speed_rps)
    frac = 0.25 if direction == "up" else 0.75
    return (int(cycle) - 1) * period + frac * period


def tri_cut_reach(speed_rps, pos_gain):
    """Worst-case distance the Hand can end past the mid-ramp point, PURE.

    Three terms, all in the direction of travel: one knot of loop lateness
    (the cut is the first tick at or after the mid-ramp instant), the firmware
    lane's own coast past the last knot before the DISARMED heartbeat lands
    (0 to ~100 ms later, the legacy-lane ladder modelled by hand_gap_target),
    and the BUG-105 offset vel_ff / pos_gain the ODrive holds from the
    velocity feedforward it was last given. The last two trade against each
    other as the lane decays, so the worst sum over every disarm instant is
    taken, not the sum of the two maxima."""
    v = abs(float(speed_rps))
    worst = 0.0
    n = 600
    for i in range(n + 1):
        g = 1.2 * HAND_WINDDOWN_S * i / n
        p, vv = hand_gap_target(0.0, v, g)
        worst = max(worst, p + abs(vv) / float(pos_gain))
    return v * SEG_T + worst


def plan_tri_cut(start_rev, span_rev, speed_rps, direction, cycle, pos_gain,
                 top_stop_rev):
    """The automated cut's plan, PURE. Returns (plan dict, refusal or None).

    A down cut is refused when its worst-case end (tri_cut_reach below the
    mid-ramp point) comes within TRI_CUT_STOP_MARGIN_REV of the bottom stop;
    an up cut likewise against ``top_stop_rev``, and so is any cut whose
    triangle top (start + span) comes that close to ``top_stop_rev``."""
    p_mid = float(start_rev) + 0.5 * float(span_rev)
    reach = tri_cut_reach(speed_rps, pos_gain)
    sign = 1.0 if direction == "up" else -1.0
    plan = {"direction": direction, "cycle": int(cycle),
            "t_cut": tri_cut_time(span_rev, speed_rps, direction, cycle),
            "p_mid": p_mid, "speed": float(speed_rps),
            "expected_offset": sign * float(speed_rps) / float(pos_gain),
            "worst_end": p_mid + sign * reach}
    top_ceil = float(top_stop_rev) - TRI_CUT_STOP_MARGIN_REV
    if float(start_rev) + float(span_rev) > top_ceil:
        return plan, (
            f"the triangle itself reaches {float(start_rev) + float(span_rev):.2f} "
            f"rev, within {TRI_CUT_STOP_MARGIN_REV} rev of the top stop "
            f"{top_stop_rev:.2f} rev (--top-stop): needs <= {top_ceil:.2f}. "
            f"Lower --tri-span or park lower")
    if direction == "down":
        floor = TRI_CUT_BOTTOM_STOP_REV + TRI_CUT_STOP_MARGIN_REV
        if plan["worst_end"] < floor:
            return plan, (
                f"--tri-cut down at {speed_rps:g} rev/s cuts at {p_mid:.2f} rev "
                f"and could end at {plan['worst_end']:.2f} rev (one knot late + "
                f"the lane's coast + the vel_ff/pos_gain offset), within "
                f"{TRI_CUT_STOP_MARGIN_REV} rev of the bottom stop "
                f"{TRI_CUT_BOTTOM_STOP_REV:+.2f} rev: needs >= {floor:.2f}. "
                f"Raise --tri-span, lower --tri-speed or park higher")
    else:
        ceil = float(top_stop_rev) - TRI_CUT_STOP_MARGIN_REV
        if plan["worst_end"] > ceil:
            return plan, (
                f"--tri-cut up at {speed_rps:g} rev/s cuts at {p_mid:.2f} rev "
                f"and could end at {plan['worst_end']:.2f} rev, within "
                f"{TRI_CUT_STOP_MARGIN_REV} rev of the top stop "
                f"{top_stop_rev:.2f} rev (--top-stop): needs <= {ceil:.2f}. "
                f"Lower --tri-span or --tri-speed")
    return plan, None


def tri_cut_plan_line(plan):
    return (f"tri-cut plan: the {plan['direction']} ramp of cycle "
            f"{plan['cycle']}, cut at stage t={plan['t_cut']:.3f} s near "
            f"{plan['p_mid']:+.3f} rev moving {plan['speed'] * (1 if plan['direction'] == 'up' else -1):+.2f} "
            f"rev/s; expected offset speed/pos_gain {plan['expected_offset']:+.3f} "
            f"rev; worst-case end {plan['worst_end']:+.3f} rev")


def tri_cut_report_lines(plan, cut, echo, settled, fault_name, hb, axis_state,
                         pos_gain, echo_pre=None, disarm="heartbeat"):
    """The cut's evidence lines, PURE (the Sitting records these).

    cut: (stage t, knot pos, knot vel, next knot pos) of the LAST frame sent.
    echo: the cached HAND_CMD_ECHO after the disarm, (t_us, pos, vel_ff) or
    None: the firmware's own last command, i.e. the ODrive's final input_pos
    and vel_ff. settled: (mean pos, drift, n samples) or None.
    echo_pre: the HAND_CMD_ECHO cached when the disarm was sent, same shape.
    disarm: 'heartbeat' or 'now' (--tri-cut-disarm).

    The bridge emits the echo only for frames the lane STREAMED (telemetry.cpp,
    the interp_hand_sent() delta), so the last echo after the disarm is the
    last streamed frame before the output gate fell: the vel_ff the FW 49
    suppress edge had to zero. The BUG-105 hold frame itself never echoes."""
    t, kp, kv, kp1 = cut
    how = ("one DISARMED heartbeat sent at once (--tri-cut-disarm now)"
           if disarm == "now" else
           "the heartbeat thread's next DISARMED tick (0-100 ms)")
    out = [f"tri-cut: {plan['direction']} ramp, cycle {plan['cycle']}, cut at "
           f"stage t={t:.3f} s (planned {plan['t_cut']:.3f} s). Nothing was sent "
           f"after this frame but the DISARMED heartbeat: {how}.",
           f"  last commanded (the last frame sent): knot {kp:+.4f} rev at "
           f"{kv:+.2f} rev/s (its next knot {kp1:+.4f} rev)"]
    if echo_pre is not None and len(echo_pre) > 2:
        out.append(f"  HAND_CMD_ECHO before the disarm: input_pos "
                   f"{echo_pre[1]:+.4f} rev, vel_ff {echo_pre[2]:+.2f} rev/s")
    else:
        out.append("  HAND_CMD_ECHO before the disarm: none cached")
    if echo is not None and len(echo) > 2:
        out.append(f"  firmware's last command to the ODrive (HAND_CMD_ECHO): "
                   f"input_pos {echo[1]:+.4f} rev, vel_ff {echo[2]:+.2f} rev/s "
                   f"(the lane coasts on its own ladder until the disarm lands)")
    else:
        out.append("  firmware's last command: no HAND_CMD_ECHO cached")
    if settled is None:
        out.append("  settled position: NOT READ (no fresh telemetry after the "
                   "disarm) -- read it with bench_hand_frame_bench.py status")
    else:
        sp, drift, n = settled
        out.append(f"  settled position: {sp:+.4f} rev (mean of {n} telemetry "
                   f"samples, {TRI_CUT_SETTLE_S:.1f} to "
                   f"{TRI_CUT_SETTLE_S + TRI_CUT_DRIFT_S:.1f} s after the "
                   f"disarm); drift {drift:.4f} rev over that window")
        out.append(f"  offset vs the last knot: {sp - kp:+.4f} rev (expected "
                   f"{plan['expected_offset']:+.4f} = speed/{pos_gain:g} plus the "
                   f"lane's coast to the disarm)")
        if echo is not None and len(echo) > 2:
            out.append(f"  offset vs the firmware's last command: {sp - echo[1]:+.4f} "
                       f"rev (expected vel_ff/{pos_gain:g} = "
                       f"{echo[2] / pos_gain:+.4f} rev)")
    latch = "none"
    if hb is not None:
        bits = []
        if int(hb.lead_clamp_mask) & 0x40:
            bits.append("hand lead clamp ON")
        if int(hb.max_dev_leg) != 0xFF:
            bits.append(f"max_dev latch leg={int(hb.max_dev_leg)} "
                        f"dev={float(hb.max_dev_value):+.4f}")
        latch = ", ".join(bits) or "none"
    out.append(f"  fault_state {fault_name}; guard/latch: {latch}; hand "
               f"axis_state {axis_state}")
    out.append(tri_cut_live_ff_line(echo, pos_gain))
    return out


# A live feedforward at the gate fall is one whose stale offset (vel_ff /
# pos_gain, the pre-FW 49 settle) would exceed BUG-105's 0.05 rev pass bar:
# below it a cut proves nothing either way.
TRI_CUT_LIVE_FF_OFFSET_REV = 0.05


def tri_cut_live_ff_line(echo, pos_gain):
    """The one verdict line: did the disarm land on a live feedforward? Read
    off the last streamed echo (the frame the output gate fell on)."""
    if echo is None or len(echo) < 3:
        return ("  disarm landed on a live feedforward: unknown (no HAND_CMD_ECHO "
                "cached)")
    v = float(echo[2])
    live = abs(v) / pos_gain > TRI_CUT_LIVE_FF_OFFSET_REV
    return (f"  disarm landed on a live feedforward: {'yes' if live else 'no'} "
            f"(echo vel_ff {v:+.2f} rev/s before it; live means |vel_ff|/"
            f"{pos_gain:g} > {TRI_CUT_LIVE_FF_OFFSET_REV} rev)")


# ── moving_gap (row 17b): the falling-edge decay, taken while the hand MOVES ──

def hand_gap_target(p0, v, g, seg_t=SEG_T, maxext=MAX_EXTRAP_DT_S,
                    decay_t=EXTRAP_DECAY_DT_S):
    """The FW 17 hand lane's OWN (pos, vel) ``g`` seconds after its last knot.

    A 1:1 port of the hand block's Mode-1/2/3 ladder (``leg_interp.cpp``:
    Mode 1 :706-719, Mode 2 :727-732, Mode 3 :733-747) for the ONE case the
    moving_gap stage streams: a constant-velocity ramp, so ``accel[6] == 0``
    (the pump hard-zeroes it on every frame) and hence ``s_jerk[6] == 0`` (the
    firmware's jerk EMA over a constant acceleration, :416-424). With a = j = 0
    the cubic terms vanish and the ladder collapses to closed form — which is
    why this is an EXACT prediction rather than a fit, and why a disagreement
    on the bench convicts the firmware rather than the model.

    Mode 1 is exactly linear here and that is not an approximation: with
    ``p1 = p0 + v·T`` and ``v0 == v1 == v`` the Hermite basis sums to
    ``h01 + h10 + h11 = s``, so ``pos = p0 + v·g`` identically.
    """
    v = float(v)
    p0 = float(p0)
    g = float(g)
    if g <= 0.0:
        return p0, v
    if g <= seg_t:                       # Mode 1 — Hermite to the u1 endpoint
        return p0 + v * g, v
    endp = p0 + v * seg_t                # the u1 endpoint state (endp, v)
    over = g - seg_t
    if over <= maxext:                   # Mode 2 — Taylor, a = j = 0 ⇒ constant v
        return endp + v * over, v
    dt_over = over - maxext              # Mode 3 — linear velocity decay to zero
    dec = 1.0 - dt_over / decay_t
    if dec < 0.0:
        dec = 0.0
    pos_b = endp + v * maxext
    extra = (v * (decay_t * 0.5) if dt_over >= decay_t
             else v * dt_over * (1.0 - dt_over / (2.0 * decay_t)))
    return pos_b + extra, v * dec


class MovingGapPlan:
    """Which streamed frames carry the hand channel — the row-17b schedule.

    Frame-INDEXED, not time-windowed like the ``gap`` stage, because "withhold
    N knots" is a statement about frames: the 40 Hz loop's absolute-schedule
    tick is the knot, and counting frames makes the withheld set exact under
    scheduler jitter instead of approximately-right. The firmware-side gap is
    therefore ``(N + 1) · SEG_T`` — from the LAST hand-bearing knot to the
    re-entry knot, which is the interval the hand lane's own clock ages over.
    """

    def __init__(self, gap_at_s, gap_knots, knot_dt=SEG_T):
        n = int(gap_knots)
        if n < 1:
            raise ValueError("gap_knots must be >= 1")
        self.knot_dt = float(knot_dt)
        self.n = n
        self.first = int(round(float(gap_at_s) / self.knot_dt))
        if self.first < 1:
            # At least one hand-bearing frame must precede the gap or the lane
            # never latches (s_hand_active stays false and there is nothing to
            # decay — the stage would measure the un-armed case).
            raise ValueError("gap_at_s must leave at least one hand-bearing frame")
        self.last = self.first + n - 1
        self.reentry = self.last + 1

    def with_hand(self, idx):
        return not (self.first <= int(idx) <= self.last)

    def is_reentry(self, idx):
        return int(idx) == self.reentry

    @property
    def fw_gap_s(self):
        """Last hand-bearing knot → re-entry knot, i.e. the hand lane's own age."""
        return (self.n + 1) * self.knot_dt


# Pass-criteria bars. Every one is derived from a firmware constant or a
# measured bench number — never a round number chosen for looking safe.
#
# MG_COAST_TOL_FLOOR_REV — the three candidate lane behaviours are separated by
#   at least v·(HAND_COAST_S − SEG_T) = 0.08·v rev (DECAY 0.105·v vs
#   HOLD-AT-ENDPOINT 0.025·v; NO-WIND-DOWN sits further out at gap·v). The
#   tolerance is a QUARTER of that separation so the discriminator cannot be
#   ambiguous, floored at 0.010 rev = 0.32 mm — 8x the largest static-target
#   residual this instrument has ever recorded (dev_max 0.0013 rev over the
#   600 s row-13 hold, 2026-09-04).
# MG_FROZEN_SPAN_REV — past HAND_WINDDOWN_S the model says the target is
#   EXACTLY constant, so this bar only has to exceed instrument noise on a
#   static echo: 0.005 rev is ~4x that same 0.0013 rev floor, while a lane that
#   failed to decay would sweep 0.5 rev/s × 0.09 s = 0.045 rev across the same
#   window — 9x the bar.
# MG_TRACK_BAR_REV — 0.10 rev = 3.16 mm, ~1.6x the worst hand tracking sample
#   sitting two measured at ANY speed (1.92 mm on the row-14 triangle, 1.85 mm
#   on the row-15 stroke) and 5 % of MAX_LEAD_HAND_REV. The decay decelerates
#   the hand from 0.5 rev/s to rest in 0.11 s — 4.5 rev/s², an order below the
#   stroke's ~1500 rev/s² — so the tracking task here is EASIER than row 14's.
# MG_REENTRY_BAR_REV — the predicted step is v·(fw_gap − HAND_COAST_S) =
#   0.5 × (0.250 − 0.105) = 0.0725 rev = 2.29 mm. 0.25 rev is 3.4x that, and
#   sits at 12.5 % of MAX_LEAD_HAND_REV (2.0), 10 % of MAX_DEVIATION_HAND_REV
#   (2.5) and 5 % of the pump's 5.0 rev hand step gate — so the driver's own
#   refusal fires long before any firmware guard can, which is what makes it
#   meaningful to run this stage OBSERVE-FIRST.
MG_COAST_TOL_FLOOR_REV = 0.010
MG_FROZEN_SPAN_REV = 0.005
MG_TRACK_BAR_REV = 0.10
MG_REENTRY_BAR_REV = 0.25


def evaluate_moving_gap(samples, p0, v0, fw_gap_s, reentry_step_rev,
                        lead_bit_ticks, total_ticks,
                        reentry_bar_rev=MG_REENTRY_BAR_REV,
                        coast_tol_floor=MG_COAST_TOL_FLOOR_REV,
                        frozen_span_bar=MG_FROZEN_SPAN_REV,
                        track_bar=MG_TRACK_BAR_REV):
    """Score the five row-17b criteria on a recorded gap trace. PURE.

    ``samples`` — one tuple per streamed tick inside the WITHHELD window:
    ``(g_s, echo_rev|None, enc_ex_rev|None, pred_rev)``, with ``g_s`` measured
    from the last hand-bearing SEND. Two timing terms sit on that: the uplink
    (~1-1.5 ms) and the echo's own age (≤ 10 ms at TELEM_RATE_HZ 100). Together
    they are worth ≤ 0.006 rev MID-DECAY at the bench speed and EXACTLY ZERO in
    the two windows the tight bars live in — G1 reads the last sample and G2 the
    frozen tail, where the target's velocity is 0 and a mis-timed sample of a
    static value is the same value. G3's bar (0.10 rev) dwarfs the mid-decay
    term by 16x.
    ``p0`` / ``v0`` — the hand ``u0``/``v0`` of that last hand-bearing frame.
    ``reentry_step_rev`` — planned(t_reentry) − the firmware's last gap target.

    Returns a list of ``{'id', 'name', 'verdict', 'detail'}`` dicts; verdict is
    ``PASS`` / ``FAIL`` / ``SKIP`` (SKIP always carries the reason it could not
    be judged — never a silent omission, per the row-17 fiction).
    """
    out = []
    echoes = [(g, e) for (g, e, _x, _p) in samples if e is not None]

    # ── G1: the three-way coast discriminator (the headline) ─────────────────
    if not echoes:
        out.append({'id': 'G1', 'name': 'firmware-target coast',
                    'verdict': 'SKIP',
                    'detail': 'no HAND_CMD_ECHO landed inside the gap'})
    elif fw_gap_s <= SEG_T + MAX_EXTRAP_DT_S:
        out.append({'id': 'G1', 'name': 'firmware-target coast',
                    'verdict': 'SKIP',
                    'detail': (f'gap {fw_gap_s * 1e3:.0f} ms never reaches Mode 3 '
                               f'(needs > {(SEG_T + MAX_EXTRAP_DT_S) * 1e3:.0f} ms) '
                               f'— the decay and no-wind-down models coincide')})
    else:
        g_last, e_last = echoes[-1]
        coast = e_last - p0
        m_decay = hand_gap_target(0.0, v0, g_last)[0]
        m_hold = v0 * SEG_T                     # the mode the rule forbids
        m_none = v0 * g_last                    # no wind-down at all
        tol = max(coast_tol_floor,
                  0.25 * abs(v0) * (HAND_COAST_S - SEG_T))
        cands = (('DECAY (normative)', m_decay), ('HOLD-AT-ENDPOINT', m_hold),
                 ('NO WIND-DOWN', m_none))
        nearest = min(cands, key=lambda c: abs(coast - c[1]))
        ok = abs(coast - m_decay) <= tol and nearest[1] == m_decay
        out.append({
            'id': 'G1', 'name': 'firmware-target coast',
            'verdict': 'PASS' if ok else 'FAIL',
            'detail': (f'{coast:+.4f} rev at g={g_last * 1e3:.0f} ms vs '
                       f'DECAY {m_decay:+.4f} / HOLD {m_hold:+.4f} / '
                       f'NONE {m_none:+.4f} (tol ±{tol:.4f}) — nearest: '
                       f'{nearest[0]}')})

    # ── G2: the target is FROZEN once the wind-down completes ────────────────
    frozen = [e for (g, e) in echoes if g >= HAND_WINDDOWN_S]
    if len(frozen) < 2:
        out.append({'id': 'G2', 'name': 'target frozen after wind-down',
                    'verdict': 'SKIP',
                    'detail': (f'{len(frozen)} echo sample(s) past '
                               f'{HAND_WINDDOWN_S * 1e3:.0f} ms — need >= 2 '
                               f'(lengthen --gap-knots)')})
    else:
        span = max(frozen) - min(frozen)
        out.append({'id': 'G2', 'name': 'target frozen after wind-down',
                    'verdict': 'PASS' if span <= frozen_span_bar else 'FAIL',
                    'detail': (f'span {span:.5f} rev over {len(frozen)} samples '
                               f'(bar {frozen_span_bar:.4f})')})

    # ── G3: the encoder tracks the DECAYED target, not the planned one ───────
    devs = [abs(x - pr) for (_g, _e, x, pr) in samples if x is not None]
    if not devs:
        out.append({'id': 'G3', 'name': 'encoder tracks the decayed target',
                    'verdict': 'SKIP', 'detail': 'no telemetry inside the gap'})
    else:
        worst = max(devs)
        out.append({'id': 'G3', 'name': 'encoder tracks the decayed target',
                    'verdict': 'PASS' if worst <= track_bar else 'FAIL',
                    'detail': (f'worst |enc+vel·age − model| {worst:.4f} rev '
                               f'({worst * MM_PER_REV:.2f} mm, bar '
                               f'{track_bar:.3f} rev)')})

    # ── G4: the re-entry step is bounded ─────────────────────────────────────
    if reentry_step_rev is None:
        out.append({'id': 'G4', 'name': 're-entry step bounded',
                    'verdict': 'SKIP', 'detail': 'the stage never re-entered'})
    else:
        pred = v0 * (fw_gap_s - HAND_COAST_S)
        out.append({'id': 'G4', 'name': 're-entry step bounded',
                    'verdict': ('PASS' if abs(reentry_step_rev) <= reentry_bar_rev
                                else 'FAIL'),
                    'detail': (f'{reentry_step_rev:+.4f} rev '
                               f'({reentry_step_rev * MM_PER_REV:+.2f} mm) vs '
                               f'predicted {pred:+.4f}, bar '
                               f'±{reentry_bar_rev:.3f}')})

    # ── G5: the hand lead clamp never engaged ────────────────────────────────
    out.append({'id': 'G5', 'name': 'hand lead clamp never engaged',
                'verdict': 'PASS' if lead_bit_ticks == 0 else 'FAIL',
                'detail': (f'lead_clamp_mask bit 6 set on {lead_bit_ticks} of '
                           f'{total_ticks} SAMPLED ticks — a 40 Hz sample of a '
                           f'500 Hz flag, NOT a duty; the duty is the [hand7] '
                           f'`lead` delta across the stage')})
    return out

# ── stroke_cut (BUG-55): the FW 37 Hand C1 stop, exercised on the bench Hand ──
# Every scheduled frame is stamped SC_LEAD_S ahead of its send (knot u0 of
# global frame g plays at t_wall0 + SC_LEAD_S + g*SEG_T), so ordinary 40 Hz
# send jitter never ends a cover: a send may be up to SC_LEAD_S + 56 ms late
# before the firmware would start a stop the stage did not ask for.
SC_LEAD_S = SEG_T


_SC_LINES = []      # every stroke_cut console line worth keeping (sidecar)
_SC_RUNS = []       # one dict per scored run: verdict, criteria, counter deltas


def _sc_say(line):
    """Print a stroke_cut evidence line and keep it for the sidecar."""
    print(line)
    _SC_LINES.append(line)


def _write_sc_report(path, args, plan, rc):
    """Save the stage's verdicts, counter deltas and plan lines beside the CSV
    (the 2026-11-11 debrief had to mark them unverified: nothing held them)."""
    import json
    doc = {'stage': 'stroke_cut', 'written': datetime.datetime.now().isoformat(),
           'rc': rc,
           'args': {k: getattr(args, k, None) for k in
                    ('cut_mode', 'stroke_top', 'stroke_peak_vel', 'cut_at_vel',
                     'stroke_accel', 'top_stop', 'repeat', 'cut_max_dev')},
           'plan': None if plan is None else {
               'start': plan.start, 'cut_frame': plan.cut,
               'path': plan.stop['path'], 'entry_v': plan.stop['entry'][1],
               'modelled_end': plan.stop['end_rev'], 'worst_stop': plan.env_hi,
               'abort_hold': plan.abort_hi,
               'bench_stop_needed': SC.bench_stop_needed(plan)},
           'runs': _SC_RUNS, 'lines': _SC_LINES}
    with open(path, "w") as f:
        json.dump(doc, f, indent=1, default=str)


def _hb_counters(hb):
    if hb is None:
        return None
    return {k: int(getattr(hb, k)) for k in
            ('sched_hand_c1_stops', 'sched_stops', 'sched_refused',
             'sched_demoted', 'rx_age_max_us')}


def _delta(hb1, hb0, key):
    if hb1 is None or hb0 is None:
        return None
    return hb1[key] - hb0[key]


def sc_temp_text(d):
    """The drive's reported temperatures from its cached DIAGNOSTIC, PURE."""
    if d is None:
        return "temperatures: no hand DIAGNOSTIC cached"
    tm, tf = float(d.temp_motor), float(d.temp_fet)
    note = (" (both 0.0: the drive may not be reporting temperatures)"
            if tm == 0.0 and tf == 0.0 else "")
    return f"motor {tm:.1f} C, FET {tf:.1f} C{note}"


def sc_tally_line(flown, total, passed, run, why, done):
    """The stroke_cut stage's closing tally, PURE. ``flown`` counts brakes
    whose cut window completed and was scored; ``run`` is the run in progress
    or last started."""
    if done and why is None and flown == total and passed == total:
        return f"TALLY: {flown} of {total} brakes flown, all PASS"
    tail = why if why is not None else "the stage was interrupted (Ctrl-C, E-stop or an exception)"
    return (f"TALLY: {flown} of {total} brakes flown, {passed} PASS; stopped at "
            f"run {run} of {total}: {tail}")


def _run_stroke_cut(args, client, pump, sched_cmd, w, drain_cd, plan, start):
    """The armed stroke_cut loop. Returns 0 when every run PASSes, 1 on a FAIL,
    2 on an abort. Belts: the pump (every frame), the velocity-compensated
    deviation belt (--max-dev against the plan, --cut-max-dev against the
    MODELLED firmware stop inside the cut window), fault / CLOSED_LOOP checks
    every tick, a HAS_SCHED check on every frame, and the caller's finally
    disarms. The hand is disarmed only from a HOLD (vel_ff 0 on the wire):
    the bridge does not flush vel_ff on a guard DISABLED, so a disarm while
    moving leaves the hand at input_pos + vel_ff/pos_gain."""
    T = SEG_T
    t_wall0 = time.time()
    _iq_begin(t_wall0)        # native-rate iq sidecar, same zero as this CSV's t
    segs = []                 # (g0, kind, fn(local_s) -> rev): what the FIRMWARE plays
    g = 0
    max_dev = 0.0
    worst_late = 0.0
    any_fail = False

    def ref_at(now):
        idx = (now - t_wall0 - SC_LEAD_S) / T
        cur = None
        for seg in segs:
            if seg[0] <= idx:
                cur = seg
        if cur is None:
            return start, 'hold'
        return cur[2]((idx - cur[0]) * T), cur[1]

    def send(kn, kind_now):
        """Send global frame g; run the per-tick belts. Returns None or an
        abort string."""
        nonlocal g, max_dev, worst_late
        t_send = t_wall0 + g * T
        lag = t_send - time.time()
        if lag > 0:
            time.sleep(lag)
        now = time.time()
        worst_late = max(worst_late, now - t_send)
        epoch_us = (t_wall0 + SC_LEAD_S + g * T) * 1e6
        sp, why = pump.build(sched_cmd(epoch_us, kn), t_origin_us=int(now * 1e6))
        if sp is None:
            return f"pump refused a stroke_cut frame: {why}"
        if not (int(sp.flags) & FLAG_HAS_SCHED):
            return "frame built without HAS_SCHED (would play on the legacy lane)"
        client.send_stream(int(MsgType.SETPOINT), sp.pack())
        g += 1
        # belts
        tm_snap, enc_age = _telem_with_age()
        enc = None if tm_snap is None else float(tm_snap.pos_rev[HAND])
        encv = 0.0 if tm_snap is None else float(tm_snap.vel_rps[HAND])
        ref, kind = ref_at(time.time())
        bound = args.cut_max_dev if kind == 'cut' else args.max_dev
        if enc is not None:
            dev = abs(ref - (enc + encv * enc_age))
            max_dev = max(max_dev, dev)
            if dev > bound:
                return (f"deviation belt |{ref:.3f} - ({enc:.3f} + {encv:.1f}·"
                        f"{enc_age * 1e3:.0f}ms)| = {dev:.3f} rev > {bound} "
                        f"({'modelled firmware stop' if kind == 'cut' else 'plan'})")
        fs = _fault()
        hb = _hb()
        if fs not in (None, int(FaultState.NONE)):
            msg = f"firmware fault {_fault_name(fs)}"
            if hb is not None:
                msg += (f"; max_dev latch leg={int(hb.max_dev_leg)} "
                        f"dev={float(hb.max_dev_value):+.4f} "
                        f"u0={float(hb.max_dev_u0):+.4f} enc={float(hb.max_dev_enc):+.4f}")
            return msg
        dlive = _hand_diag()
        if dlive is not None and int(dlive.axis_state) != CLOSED_LOOP:
            return f"hand left CLOSED_LOOP (axis_state={dlive.axis_state})"
        with _lock:
            echo = _cache["echo"]
        w.writerow([f"{now - t_wall0:.3f}",
                    "withheld" if kn is None else f"{kn[0]:.5f}",
                    "" if enc is None else f"{enc:.5f}",
                    "" if tm_snap is None else f"{encv:.3f}",
                    "" if echo is None else f"{echo[1]:.5f}",
                    "" if fs is None else fs,
                    "" if hb is None else int(hb.lead_clamp_mask),
                    "", "" if dlive is None else int(dlive.axis_state),
                    "" if tm_snap is None else f"{enc_age:.6f}",
                    f"{ref:.5f}" if kind == 'cut' else "",
                    "" if dlive is None else f"{float(dlive.iq_measured):.4f}",
                    "" if dlive is None else f"{float(dlive.iq_setpoint):.4f}"])
        drain_cd()
        return None

    n_pre = int(round(SC.PRE_HOLD_S / T))
    n_settle = int(round(SC.SETTLE_S / T))
    # --repeat takes any count (2026-11-20, FEAT-45: 150 brakes in one armed
    # run). What a count cap could have protected is an explicit stop instead:
    # the stage ends at the first brake that is not PASS (after its gentle
    # return, so the disarm is from a hold at the start), the first fault or
    # belt abort, and the first sched_refused > 0; every run prints a progress
    # line with the drive's reported temperatures; and the tally line below is
    # printed however the stage ends, an exception or Ctrl-C included.
    tally = {'flown': 0, 'passed': 0, 'run': 0, 'why': None, 'done': False}

    def _halt(rc, text):
        _sc_say(text)
        tally['why'] = text
        return rc

    def _runs():
        any_fail = False
        for run in range(1, args.repeat + 1):
            tally['run'] = run
            _sc_say(f"run {run} of {args.repeat}: {tally['flown']} flown, "
                    f"{tally['passed']} PASS so far; {sc_temp_text(_hand_diag())}")
            # ── the stroke, up to and including the last hand frame ──────────────
            g_stroke = g
            segs.append((g_stroke, 'stroke', lambda lt: plan.traj.sample(lt)[0]))
            hb0 = _hb_counters(_hb())
            for k in range(plan.cut + 1):
                why = send(SC.frame_knots(plan.traj, k), 'stroke')
                if why:
                    return _halt(2, f"ABORT (run {run}, stroke frame {k}): {why}")
                if k == n_pre:
                    hbd = _hb_counters(_hb())
                    if _delta(hbd, hb0, 'sched_demoted'):
                        return _halt(2, f"ABORT (run {run}): sched_demoted rose during the "
                                     f"pre-hold — the frames are playing on the LEGACY lane, "
                                     f"so this stage would measure nothing (time sync?)")
            # ── the cut: leg-only frames from here (HAS_HAND clear) ──────────────
            g_cut = g - 1
            stamp_cut = t_wall0 + SC_LEAD_S + g_cut * T
            kn_cut = plan.knots
            segs.append((g_cut, 'cut', lambda lt, kn=kn_cut: SC.model_target(kn, lt)[0]))
            with _lock:
                _cache["rec"] = {"enc": [], "echo": []}
            lead_seen = False
            for _ in range(n_settle):
                why = send(None, 'cut')
                hb = _hb()
                if hb is not None and int(hb.lead_clamp_mask) & 0x40:
                    lead_seen = True
                if why:
                    with _lock:
                        _cache["rec"] = None
                    return _halt(2, f"ABORT (run {run}, cut window): {why}")
            with _lock:
                rec = _cache["rec"]
                _cache["rec"] = None
            hb1 = _hb_counters(_hb())
            echo_w = [(t, p) for t, p in rec["echo"] if t >= stamp_cut]
            enc_w = [(t, p) for t, p in rec["enc"] if t >= stamp_cut]
            d_c1 = _delta(hb1, hb0, 'sched_hand_c1_stops')
            d_stops = _delta(hb1, hb0, 'sched_stops')
            d_ref = _delta(hb1, hb0, 'sched_refused')
            verdict, crit, summ = SC.evaluate_stroke_cut(
                plan, echo_w, enc_w, stamp_cut + plan.stop['g_end'], d_c1, d_stops, d_ref)
            events = []
            if lead_seen:
                events.append("hand lead clamp sampled ON")
            if d_ref:
                events.append(f"sched_refused +{d_ref} (latched hold)")
            if hb1 is not None:
                events.append(f"rx_age_max {hb1['rx_age_max_us']} us")
            events.append(f"worst send lateness {worst_late * 1e3:.1f} ms")
            events.append(f"max belt residual {max_dev:.3f} rev")
            _sc_say(SC.verdict_line(run, plan, verdict, summ, d_c1, d_stops,
                                    ", ".join(events)))
            for c in crit:
                _sc_say(f"    {c['id']} {c['verdict']:<4} {c['name']}: {c['detail']}")
            _sc_say(f"    counter deltas (run {run}): sched_hand_c1_stops {d_c1} "
                    f"sched_stops {d_stops} sched_refused {d_ref}")
            _SC_RUNS.append({'run': run, 'verdict': verdict, 'criteria': crit,
                             'summary': summ, 'sched_hand_c1_stops': d_c1,
                             'sched_stops': d_stops, 'sched_refused': d_ref,
                             'events': events, 'hb_before': hb0, 'hb_after': hb1})
            any_fail = any_fail or verdict != 'PASS'
            tally['flown'] += 1
            tally['passed'] += int(verdict == 'PASS')
            hold = summ['hold']
            if hold is None:
                return _halt(2, f"ABORT (run {run}): no hand echo after the cut — "
                             "the firmware hold is unknown, so no continuous resume "
                             "can be built; disarming at the hold.")
            if d_ref:
                return _halt(1, f"STOP (run {run}): sched_refused +{d_ref}, the hand "
                             "group latched a refused frame; disarming at the hold.")
            # ── continuous resume from the hold, then back to the start ──────────
            ret = SC.return_profile(hold, start)
            g_ret = g
            segs.append((g_ret, 'return', lambda lt, r=ret: r.sample(lt)[0]))
            hbr = hb1
            n_ret = int(ret.duration / T) + 1
            n_chk = int(round(SC.RESUME_HOLD_S / T)) - 1
            for k in range(n_ret):
                why = send(SC.frame_knots(ret, k), 'return')
                if why:
                    return _halt(2, f"ABORT (run {run}, return frame {k}): {why}")
                if k == n_chk:
                    d = _delta(_hb_counters(_hb()), hbr, 'sched_refused')
                    if d:
                        return _halt(2, f"ABORT (run {run}): the resume AT the hold "
                                     f"{hold:.4f} rev was refused (sched_refused +{d}) — "
                                     f"the firmware hold is not where the echo says; "
                                     f"disarming at the hold, the return move NOT sent.")
            # The first brake that is not PASS ends the stage, AFTER its return:
            # the Hand is back at the start and the disarm is from that hold.
            if verdict != 'PASS':
                return _halt(1, f"STOP (run {run}): the brake was {verdict}; the "
                             f"stage stops at the first brake that is not PASS "
                             f"(the Hand returned to the start first).")
        tally['done'] = True
        _sc_say(f"stage 'stroke_cut' done: {args.repeat} run(s), "
                f"{'all PASS' if not any_fail else 'at least one FAIL'}; max belt "
                f"residual {max_dev:.4f} rev; worst send lateness {worst_late * 1e3:.1f} ms")
        return 1 if any_fail else 0

    try:
        return _runs()
    finally:
        _sc_say(sc_tally_line(tally['flown'], args.repeat, tally['passed'],
                              tally['run'], tally['why'], tally['done']))


def _tri_cut_observe(plan, cut, sleep=time.sleep, clock=time.monotonic,
                     echo_pre=None, disarm="heartbeat"):
    """After the --tri-cut disarm: read, never send. Waits TRI_CUT_SETTLE_S,
    then averages the cached Hand telemetry over TRI_CUT_DRIFT_S (fresh samples
    only), and returns the report lines. The client keeps running (its
    heartbeat now DISARMED), so the caches keep filling; nothing here touches
    the link."""
    t0 = clock()
    pos = []
    while clock() - t0 < TRI_CUT_SETTLE_S + TRI_CUT_DRIFT_S:
        if clock() - t0 >= TRI_CUT_SETTLE_S:
            tm, age = _telem_with_age()
            if tm is not None and age <= TRI_CUT_FRESH_S:
                pos.append(float(tm.pos_rev[HAND]))
        sleep(0.02)
    settled = None
    if pos:
        settled = (sum(pos) / len(pos), max(pos) - min(pos), len(pos))
    with _lock:
        echo = _cache["echo"]
    d = _hand_diag()
    return tri_cut_report_lines(
        plan, cut, echo, settled, _fault_name(_fault()), _hb(),
        "?" if d is None else int(d.axis_state), float(hw.ODRIVE_HAND_POS_GAIN),
        echo_pre=echo_pre, disarm=disarm)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage",
                    choices=["hold", "triangle", "step", "gap",
                             "moving_gap", "stroke_cut", "stall"],
                    default="hold")
    ap.add_argument("--duration", type=float, default=30.0,
                    help="run time after arm (s); T-H1 uses 600")
    ap.add_argument("--tri-span", type=float, default=2.0, help="triangle span (rev)")
    ap.add_argument("--tri-speed", type=float, default=0.5, help="triangle speed (rev/s)")
    ap.add_argument("--step-rev", type=float, default=6.0,
                    help="step stage: hand knot jump (rev) — must exceed the pump "
                         "gate (5.0) to demonstrate the host-side refusal")
    ap.add_argument("--gap-pre", type=float, default=3.0, help="gap stage: hand-bearing lead-in (s)")
    ap.add_argument("--gap-s", type=float, default=1.0, help="gap stage: hand-less window (s)")
    ap.add_argument("--gap-delta", type=float, default=1.0,
                    help="gap stage: re-entry displacement (rev, |value| <= 1.5 by "
                         "default, clamped to keep the bench re-entry catch-up "
                         "bounded). With --trip-guard the bound instead becomes "
                         "2.6 <= |value| <= 3.5 — see --trip-guard. The ARMED "
                         "cold-trip is also proven per-commit by the native "
                         "firmware test (tests/firmware/native/test_fault_machine.cpp, "
                         "'hand deviation: observe-first reports only; hand7 armed "
                         "it LATCHES')")
    ap.add_argument("--gap-knots", type=int, default=9,
                    help="moving_gap stage: consecutive 40 Hz frames whose "
                         "HAS_HAND bit is CLEARED (default 9). The firmware-side "
                         "gap is (N+1)·25 ms = 250 ms at the default — 1.85x the "
                         "0.135 s wind-down (SEG_T + MAX_EXTRAP_DT_S + "
                         "EXTRAP_DECAY_DT_S), so the decay COMPLETES and ~115 ms "
                         "of frozen, zero-velocity hold is observed after it. "
                         "N ≥ 5 is the floor for the decay to finish at all; "
                         "N ≤ 2 never leaves Mode 2 and measures nothing")
    ap.add_argument("--gap-at", type=float, default=None, metavar="SEC",
                    help="moving_gap stage: stage time of the falling edge "
                         "(default: --tri-span/(2·--tri-speed) = the MIDDLE of "
                         "the first ascending ramp, where the hand is at the "
                         "full triangle speed and furthest from a vertex). The "
                         "whole withheld window must stay inside one ramp — the "
                         "driver refuses otherwise, because the decay model "
                         "assumes one constant knot velocity")
    ap.add_argument("--reentry-max-rev", type=float, default=MG_REENTRY_BAR_REV,
                    metavar="REV",
                    help="moving_gap stage: refuse to COMMAND a re-entry step "
                         f"larger than this (rev, default {MG_REENTRY_BAR_REV}); "
                         "the driver aborts without sending that knot. See "
                         "MG_REENTRY_BAR_REV for the derivation")
    ap.add_argument("--max-dev", type=float, default=None, metavar="REV",
                    help="driver deviation belt |cmd − (enc + vel·age)| abort (rev), "
                         "velocity-compensated like the firmware residual; ≤ 2.0 "
                         "(the firmware hand lead clamp) so the belt fires first. "
                         "Default is per-stage (hold/step/moving_gap 0.5, triangle "
                         "0.5 + speed/pos_gain (see tri_belt_default), "
                         "gap |gap-delta|+0.5) — see _MAX_DEV_DEFAULT's derivation. "
                         "With --trip-guard the cap and default both change: "
                         "default |gap-delta|+1.0 (ABOVE the firmware band, on "
                         "purpose), and an explicit value below |gap-delta|+0.5 "
                         "is refused")
    ap.add_argument("--trip-guard", action="store_true",
                    help="gap stage only: opt-in that lifts the --gap-delta and "
                         "--max-dev caps TOGETHER to trip the ARMED "
                         "MAX_DEVIATION_HAND_REV E-STOP LIVE (2.6 <= |--gap-delta| "
                         "<= 3.5; belt defaults to |--gap-delta|+1.0). Prints the "
                         "expected outcome before the re-entry and reports PASS "
                         "on a firmware fault / FAIL naming the band otherwise. "
                         "No effect on any other stage or without this flag")
    ap.add_argument("--stroke-peak-vel", type=float, default=None, metavar="RPS",
                    help="stroke_cut: peak upward speed of the scaled stroke "
                         "(rev/s; default 70, or 40 with --cut-mode slow)")
    ap.add_argument("--stroke-top", type=float, default=8.5, metavar="REV",
                    help="stroke_cut: top of the planned stroke (rev, default "
                         "8.5). Refused unless every modelled stop on the stroke "
                         f"plus {SC.BENCH_OVERSHOOT_REV} rev stays under the "
                         f"{SC.HAND_CLIP_REV} clip")
    ap.add_argument("--stroke-accel", type=float, default=SC.STROKE_ACCEL_DEFAULT,
                    metavar="RPS2",
                    help="stroke_cut: plateau acceleration of the stroke "
                         f"(rev/s^2, default {SC.STROKE_ACCEL_DEFAULT:.0f}, max "
                         f"{SC.STROKE_ACCEL_MAX:.0f}: bench drive limits 70 A soft "
                         "/ 80 A hard, a ~1640 rev/s^2 run-up measured 13 A mean / "
                         "19 A transient; jerk ramps 20 ms)")
    ap.add_argument("--top-stop", type=float, default=SC.HAND_CLIP_REV,
                    metavar="REV",
                    help="stroke_cut and triangle --tri-cut: the bench rig's REAL top stop (rev, default "
                         f"the production clip {SC.HAND_CLIP_REV}). The planner "
                         "checks every stop against min(this, clip), so a lower "
                         "stop tightens the refusals and a higher one never "
                         "loosens them")
    ap.add_argument("--cut-at-vel", type=float, default=None, metavar="RPS",
                    help="stroke_cut: the LAST hand-bearing frame is the first "
                         "whose continued velocity at cover end + 6 ms (the FW 37 "
                         "decision instant) exceeds this upward (downward for "
                         "--cut-mode downstroke). Default 55; slow: 0.9 x peak")
    ap.add_argument("--cut-mode", choices=["upstroke", "downstroke", "slow"],
                    default="upstroke",
                    help="stroke_cut: upstroke = the FW 37 C1 stop (the test); "
                         "downstroke = cut while moving DOWN fast (control: no C1, "
                         "the C2 stop); slow = a stroke peaking below 50 rev/s "
                         "(control: the 20 ms grace then the C2 stop)")
    ap.add_argument("--repeat", type=int, default=1,
                    help="stroke_cut: runs in one armed stream, any positive "
                         "count (each returns to the start through a continuous "
                         "resume from the hold). The stage stops by itself at the "
                         "first brake that is not PASS, the first fault and the "
                         "first sched_refused > 0, prints a progress line with "
                         "the drive's temperatures per run, and ends with a TALLY "
                         "line")
    ap.add_argument("--tri-cut", choices=["up", "down"], default=None,
                    help="triangle only (BUG-105): cut the stream by itself in "
                         "the middle of the chosen ramp, exactly as a Ctrl-C "
                         "there would (no further frame, the heartbeat flags to "
                         "DISARMED), then read the settled position from the "
                         "bridge telemetry and print the cut, the firmware's "
                         "last command and the offset. Refused before the "
                         "bring-up when the worst-case end comes within "
                         f"{TRI_CUT_STOP_MARGIN_REV} rev of a stop")
    ap.add_argument("--tri-cut-cycle", type=int, default=None, metavar="N",
                    help="with --tri-cut: which triangle cycle to cut in "
                         "(1-based, default 2)")
    ap.add_argument("--tri-cut-disarm", choices=["heartbeat", "now"], default=None,
                    help="with --tri-cut: 'heartbeat' (default, the Ctrl-C wire "
                         "behaviour) lets the 10 Hz heartbeat thread carry "
                         "DISARMED, 0-100 ms after the cut; 'now' also sends one "
                         "DISARMED heartbeat straight after the cut frame, so the "
                         "firmware's 10 Hz fault tick (0-100 ms) is the only wait "
                         "and the gate falls while the lane still carries a live "
                         "vel_ff (it coasts SEG_T + MAX_EXTRAP_DT_S, then decays)")
    ap.add_argument("--cut-max-dev", type=float, default=1.9, metavar="REV",
                    help="stroke_cut: the belt inside the cut window, against the "
                         "MODELLED firmware stop (default 1.9, <= 2.0): the bench "
                         "drive cannot follow 4500 rev/s^2 at its current cap and "
                         "overshoots the commanded stop; the firmware lead clamp "
                         "(2.0) and the ARMED hand guard (2.5) stay the backstop")
    ap.add_argument("--stall-current-limit", type=float, default=ST.LIMIT_DEFAULT_A,
                    metavar="A", help="stall: the test current limit (41..50 A, default "
                                      "45); restored to the value read before")
    ap.add_argument("--stall-target", type=float, default=ST.TARGET_DEFAULT_REV,
                    metavar="REV", help="stall: ramp end in the HOMED frame (-1.1..-0.3, "
                                        "default -0.6 = 0.5 rev past the -0.10 stop)")
    ap.add_argument("--stall-speed", type=float, default=ST.SPEED_DEFAULT_RPS,
                    metavar="RPS", help="stall: ramp speed (default 1 rev/s, max 2)")
    ap.add_argument("--close-loop", action="store_true",
                    help="bring the hand ODrive up first: POSITION/PASSTHROUGH + the "
                         "operational hand gains + CLOSED_LOOP (auto-holds at the "
                         "current position — no jolt), then VERIFY it took. Needed "
                         "for every streaming stage unless the hand is already in "
                         "CLOSED_LOOP: the driver refuses to arm an IDLE hand, which "
                         "ignores the streamed lane and mimics a perfect hold")
    ap.add_argument("--arm", action="store_true", help="skip the interactive ARM prompt")
    ap.add_argument("--clear-errors", action="store_true",
                    help="send CLEAR_ERRORS (all axes) and exit — the recovery verb "
                         "after a latched guard E-STOP (no stream, no arm)")
    ap.add_argument("--csv", default=None, help="per-tick CSV (default: auto under temp/logs/)")
    ap.add_argument("--validate-only", action="store_true",
                    help="stroke_cut: build the plan from --assume-start and the "
                         "stage flags, print the plan lines (or EVERY refusal) and "
                         "exit 0 (plans) or 2 (refused) BEFORE any link, socket, "
                         "bridge or time-sync wait. Nothing is commanded")
    ap.add_argument("--assume-start", type=float, default=None, metavar="REV",
                    help="--validate-only: the Hand start position (rev) to plan from")
    args = ap.parse_args()
    if args.validate_only:
        if args.stage != "stroke_cut":
            ap.error("--validate-only only applies to --stage stroke_cut")
        if args.assume_start is None:
            ap.error("--validate-only needs --assume-start REV")
        args.stroke_peak_vel, args.cut_at_vel = SC.stroke_cut_defaults(
            args.cut_mode, args.stroke_peak_vel, args.cut_at_vel)
        try:
            vplan = SC.plan_from_args(args, args.assume_start)
        except SC.StrokeCutRefusal as e:
            print(f"REFUSED: stroke_cut from the assumed start "
                  f"{args.assume_start:+.4f} rev (validate-only; nothing was "
                  f"commanded):")
            for r in e.reasons:
                print(f"  • {r}")
            return 2
        for ln in SC.plan_lines(vplan, args.assume_start):
            print(ln)
        print("validate-only: the plan is accepted (nothing was commanded).")
        return 0
    if args.trip_guard:
        if args.stage != "gap":
            ap.error("--trip-guard only applies to --stage gap")
        if not (2.6 <= abs(args.gap_delta) <= 3.5):
            ap.error(
                f"--trip-guard requires 2.6 <= |--gap-delta| <= 3.5 rev: below "
                f"2.6 a re-entry inside the {MAX_DEVIATION_HAND_REV} rev "
                f"MAX_DEVIATION_HAND_REV band cannot trip the guard; above 3.5 "
                f"keep the catch-up bounded")
    elif abs(args.gap_delta) > 1.5:
        ap.error("--gap-delta beyond ±1.5 rev — keep the re-entry catch-up bounded")
    if args.stage == "stall":
        bad = ST.config_refusals(args.stall_current_limit, args.stall_target,
                                 args.stall_speed)
        if bad:
            ap.error("; ".join(bad))
    mg_plan = None
    if args.tri_cut is None:
        if args.tri_cut_cycle is not None:
            ap.error("--tri-cut-cycle needs --tri-cut up|down")
        if args.tri_cut_disarm is not None:
            ap.error("--tri-cut-disarm needs --tri-cut up|down")
    else:
        if args.tri_cut_disarm is None:
            args.tri_cut_disarm = "heartbeat"
        if args.stage != "triangle":
            ap.error("--tri-cut only applies to --stage triangle")
        if args.tri_cut_cycle is None:
            args.tri_cut_cycle = 2
        if args.tri_cut_cycle < 1:
            ap.error("--tri-cut-cycle must be 1 or more")
        if args.tri_span <= 0.0 or args.tri_speed <= 0.0:
            ap.error("--tri-span and --tri-speed must be positive for --tri-cut")
        t_cut = tri_cut_time(args.tri_span, args.tri_speed, args.tri_cut,
                             args.tri_cut_cycle)
        # the triangle clock starts up to TRI_HANDBACK_MAX_S after the arm
        need = t_cut + TRI_HANDBACK_MAX_S + 0.5
        if args.duration < need:
            ap.error(f"--duration {args.duration:g} s ends before the cut at "
                     f"triangle t={t_cut:.2f} s (need >= {need:.2f} s: the "
                     f"triangle starts up to {TRI_HANDBACK_MAX_S:g} s after "
                     f"the arm)")
    if args.stage == "stroke_cut":
        args.stroke_peak_vel, args.cut_at_vel = SC.stroke_cut_defaults(
            args.cut_mode, args.stroke_peak_vel, args.cut_at_vel)
        # Any positive count (2026-11-20). The old [1, 10] bound carried no
        # recorded reason (0516f9d4); the stage now stops by itself at the first
        # non-PASS brake, fault or sched_refused instead (_run_stroke_cut).
        if args.repeat < 1:
            ap.error("--repeat must be a positive whole number of runs")
        if not 0.0 < args.cut_max_dev <= MAX_LEAD_HAND_REV:
            ap.error(f"--cut-max-dev out of (0, {MAX_LEAD_HAND_REV}]")
        why_acc = SC.stroke_accel_refusal(args.stroke_accel)
        if why_acc is not None:
            ap.error(why_acc)
        try:
            sc_limit = SC.effective_limit_rev(args.top_stop)
        except ValueError as e:
            ap.error(str(e))
    elif args.stage == "moving_gap":
        if args.tri_span <= 0.0 or args.tri_speed <= 0.0:
            ap.error("--tri-span and --tri-speed must be positive for moving_gap")
        if not 0.0 < args.reentry_max_rev <= 2.0:
            ap.error("--reentry-max-rev out of (0, 2.0] "
                     "(2.0 = the firmware MAX_LEAD_HAND_REV)")
        if args.gap_at is None:
            # Mid-ramp for ANY span/speed, not a hardcoded 2.0 s: half of one
            # ramp's duration (span/speed), i.e. a quarter of the period. The
            # hand is at the full triangle speed and maximally far from either
            # vertex, which is what the constant-velocity decay model needs.
            args.gap_at = args.tri_span / (2.0 * args.tri_speed)
        if args.gap_at < 0.5:
            ap.error("--gap-at below 0.5 s — the lane needs a hand-bearing "
                     "lead-in to latch and settle before the falling edge")
        try:
            mg_plan = MovingGapPlan(args.gap_at, args.gap_knots)
        except ValueError as e:
            ap.error(f"--gap-at/--gap-knots: {e}")
        # The decay model assumes ONE constant knot velocity across the whole
        # gap, so the interval [last hand knot, re-entry knot] must lie inside a
        # single ramp. Straddling a vertex would make every criterion below
        # arithmetic on a velocity the hand never had — the row-17 lesson
        # (a stage that measures a fiction and reports a plausible number).
        ramp_s = args.tri_span / args.tri_speed
        t_lo = (mg_plan.first - 1) * SEG_T
        t_hi = mg_plan.reentry * SEG_T
        if int(t_lo // ramp_s) != int(t_hi // ramp_s):
            ap.error(f"the withheld window [{t_lo:.3f}, {t_hi:.3f}] s straddles a "
                     f"triangle vertex (ramp = {ramp_s:.3f} s) — move --gap-at or "
                     f"shorten --gap-knots")
        if args.duration < t_hi + 1.0:
            ap.error(f"--duration {args.duration:.1f} s leaves no post-re-entry "
                     f"recovery to watch (need >= {t_hi + 1.0:.1f} s)")
        if mg_plan.fw_gap_s <= HAND_WINDDOWN_S:
            print(f"⚠  --gap-knots {args.gap_knots} ⇒ a "
                  f"{mg_plan.fw_gap_s * 1e3:.0f} ms firmware gap, which does NOT "
                  f"complete the {HAND_WINDDOWN_S * 1e3:.0f} ms wind-down: the "
                  f"decay will be observed only partially (G2 will SKIP). "
                  f"--gap-knots 9 is the row-17b default.")
    if args.stage == "stall":
        # The stall stage has no deviation belt (it drives the Hand INTO a stop on
        # purpose; its bounds are hand_stall_stage.py's), so there is no default to
        # look up: _MAX_DEV_DEFAULT['stall'] was the 2026-11-20 bench KeyError.
        if args.max_dev is not None:
            ap.error("--max-dev does not apply to --stage stall (no deviation belt; "
                     "the stage's bounds are in hand_stall_stage.py)")
    else:
        if args.max_dev is None:
            if args.trip_guard:
                args.max_dev = abs(args.gap_delta) + 1.0
            elif args.stage == "gap":
                args.max_dev = max(0.5, abs(args.gap_delta) + 0.5)
            elif args.stage == "triangle":
                args.max_dev = tri_belt_default(args.tri_speed,
                                                float(hw.ODRIVE_HAND_POS_GAIN))
                if args.max_dev > MAX_LEAD_HAND_REV:
                    ap.error(f"--tri-speed {args.tri_speed:g} rev/s derives a belt of "
                             f"{args.max_dev:.3f} rev, past the firmware lead clamp "
                             f"{MAX_LEAD_HAND_REV} rev; lower --tri-speed")
            else:
                args.max_dev = _MAX_DEV_DEFAULT[args.stage]
        if args.trip_guard:
            if args.max_dev < abs(args.gap_delta) + 0.5:
                ap.error(
                    f"--trip-guard: --max-dev {args.max_dev:.3f} below "
                    f"|--gap-delta| + 0.5 = {abs(args.gap_delta) + 0.5:.3f} rev — "
                    f"the belt would abort before the firmware guard, which is "
                    f"the thing under test")
        elif args.max_dev <= 0 or args.max_dev > MAX_LEAD_HAND_REV:
            ap.error(f"--max-dev out of (0, {MAX_LEAD_HAND_REV}] "
                     f"({MAX_LEAD_HAND_REV} = firmware MAX_LEAD_HAND_REV)")

    client = TeensyLinkClient(teensy_addr=(TEENSY_IP, p.PORT_STREAM), bind_host="0.0.0.0")
    client.start()
    rpc_server = RpcServer(client)
    tod = TimeOfDayServer(rpc_server)  # noqa: F841 — keeps the bridge time-synced
    rpc = RpcClient(client)
    client.subscribe(int(MsgType.TELEMETRY), _on_telem)
    client.subscribe(int(MsgType.DIAGNOSTIC), _on_diag)
    client.subscribe(int(MsgType.HEARTBEAT_T2J), _on_hb)
    client.subscribe(int(MsgType.BRIDGE_IDENTITY), _on_ident)
    client.subscribe(int(MsgType.HAND_CMD_ECHO), _on_echo)
    client.subscribe(int(MsgType.CACHE_DIAG), _on_cachediag)   # T-H1 drop-episode instrument
    client.start_heartbeat(hz=float(p.HEARTBEAT_HZ), flags=0)   # DISARMED
    client.set_heartbeat_flags(0)

    armed = False
    tri_cut = None                      # the --tri-cut plan, set after the bring-up
    csv_f = None
    cd_f = None
    csv_path = None
    try:
        # ── Telemetry + identity ─────────────────────────────────────────────
        t0 = time.time()
        while (_hand_pos() is None or _fw_version() is None) and time.time() - t0 < 4.0:
            time.sleep(0.05)
        if _hand_pos() is None:
            print("ABORT: no telemetry from the Teensy (launch running? link dark = "
                  "version-skewed board — FW 17 required)."); return 2
        fw = _fw_version()
        if args.stage == "stroke_cut":
            why_fw = SC.stroke_cut_fw_refusal(fw)
            if why_fw is not None:
                print(f"ABORT: {why_fw}"); return 2
        if args.stage == "stall":
            why_fw = ST.stall_fw_refusal(fw)
            if why_fw is not None:
                print(f"ABORT: {why_fw}"); return 2
        if fw is not None and fw != rpc_args.EXPECTED_BRIDGE_FW_VERSION:
            print(f"ABORT: bridge_fw_version {fw} != expected "
                  f"{rpc_args.EXPECTED_BRIDGE_FW_VERSION} — lockstep flash first."); return 2
        start = _hand_pos()
        d0 = _hand_diag()               # non-blocking snapshot; '?' until one lands
        print(f"hand baseline: pos={start:+.4f} rev  "
              f"axis_state={d0.axis_state if d0 else '?'}  "
              f"active_errors={d0.active_errors if d0 else '?'}  "
              f"fault={_fault_name(_fault())}")
        # ── Recovery verb: CLEAR_ERRORS + wait for fault_state NONE ──────────
        # Runs BEFORE the fault-latched abort below — it exists precisely for
        # that state (e.g. a MAX_DEVIATION latched in T-H3b, or an SETPOINT_STALE).
        # The next re-arm's output-enable edge then runs the firmware recovery
        # slew (bounded walk-back toward the streamed command).
        if args.clear_errors:
            try:
                rpc.call(int(RpcMethod.CLEAR_ERRORS), rpc_args.encode_clear_errors())
            except RpcError as e:
                print(f"CLEAR_ERRORS refused: {e}"); return 2
            deadline = time.time() + 2.0
            while time.time() < deadline:
                if _fault() == int(FaultState.NONE):
                    print("CLEAR_ERRORS OK — fault_state NONE."); return 0
                time.sleep(0.05)
            print(f"CLEAR_ERRORS acked but fault_state still "
                  f"{_fault_name(_fault())} — a live condition re-latches "
                  f"(clear the CAUSE first).")
            return 2
        # The stall stage owns its own preconditions, bring-up, arm and restores
        # (hand_stall_stage.run_stall); none of the streaming path below applies.
        if args.stage == "stall":
            return _stall_main(args, rpc, client)

        # ── Preconditions (refuse to arm otherwise) ──────────────────────────
        # ROOT CAUSE this block exists for (2026-09-03, the first FW 17 hand
        # sitting): the hand ODrive sat in IDLE for the WHOLE ladder, so it
        # ignored every set_input_pos the streamed lane put on the wire. The
        # hold stage "passed" — a de-energised axis holds beautifully — and
        # T-H2a/T-H2b then aborted on the deviation belt with the encoder DEAD
        # FLAT under a command ramping to +0.498 / +2.344 rev (the knots the
        # aborts name; the last knot actually written to CSV is one tick
        # earlier, because the belt breaks before the row is written). The
        # firmware was blameless.
        # The leg bench has refused to arm an axis that does not read
        # CLOSED_LOOP since it was written (teensy_setpoint_bench.py:337-356);
        # this driver dropped that gate on the ONE axis that must be energised,
        # AND inverted its fail-closed sense — `if d is not None and ...`
        # silently SKIPPED the only hand-ODrive health check whenever no
        # DIAGNOSTIC had arrived, which is a coin flip at startup (see
        # _wait_hand_diag). Both halves are closed here, leg-bench shape:
        # accumulate every unmet precondition so one run shows the operator all
        # of them.
        d = _wait_hand_diag()
        problems = []
        if d is None:
            # Gate B (the post---close-loop verification below) is the AUTHORITY
            # for a --close-loop run, so this entry abort stands down for one:
            # the IDLE→CLOSED_LOOP (1→8) transition is itself a diag_changed()
            # trigger (telemetry.cpp:61), so a --close-loop bring-up PRODUCES a
            # diagnostic, and Gate B's own `dcl is None` arm already fails closed
            # for exactly this shape. Keeping the abort here would make the
            # runbook's ONLY invocation shape (every streaming row carries
            # --close-loop) the likeliest spurious abort of the sitting.
            if not args.close_loop:
                problems.append(
                    f"no DIAGNOSTIC for the hand (axis {HAND}) in {DIAG_WAIT_S:.1f} s "
                    f"— its axis_state and errors are UNKNOWN, and this gate fails "
                    f"CLOSED rather than arm blind. The likeliest cause is a stale "
                    f"or silent axis-6 DIAGNOSTIC slot, not a dead link: a quiescent "
                    f"axis changes nothing, and the forced refresh can be vetoed a "
                    f"slot at a time (see DIAG_WAIT_S). RE-RUN first; if it repeats, "
                    f"pass --close-loop (the 1→8 transition forces a diagnostic and "
                    f"hands the verdict to the post-bring-up check) and read [hand7] "
                    f"on the console")
        else:
            if int(d.axis_state) != CLOSED_LOOP and not args.close_loop:
                problems.append(
                    f"axis_state={d.axis_state}, need CLOSED_LOOP={CLOSED_LOOP} — "
                    f"an IDLE hand ignores every streamed setpoint and its encoder "
                    f"stays flat under a ramping command (pass --close-loop to bring "
                    f"the hand up here: POSITION/PASSTHROUGH + gains + CLOSED_LOOP)")
            if int(d.active_errors) != 0:
                problems.append(
                    f"active_errors={d.active_errors}, need 0 (run --clear-errors "
                    f"first, or /clear_errors when the launch is up)")
        if args.stage == "stroke_cut":
            # The bridge is the TimeOfDay CLIENT (query every 30 s once synced,
            # flag dropped 90 s after the last anchor) and this process's own
            # TimeOfDayServer is the only answerer with the launch down, so the
            # flag can only recover while THIS process lives: wait here, before
            # anything energises the hand, instead of aborting on one read.
            def _tod_flags():
                hbt = _hb()
                return None if hbt is None else int(hbt.flags)
            if not SC.wait_for_flag(
                    _tod_flags, _T2J_FLAG_TIME_SYNCED, SC.TIME_SYNC_WAIT_S,
                    on_wait=lambda: print(
                        f"waiting for the bridge TimeOfDay sync (up to "
                        f"{SC.TIME_SYNC_WAIT_S:.0f} s)")):
                problems.append(
                    f"bridge not TIME_SYNCED (HeartbeatT2J flags bit 0) after "
                    f"{SC.TIME_SYNC_WAIT_S:.0f} s with this process answering "
                    f"TimeOfDay: every HAS_SCHED frame would be DEMOTED to the "
                    f"legacy lane, so the stage would exercise the FW 17 wind-down, "
                    f"not the FW 37 scheduled stop — check the UDP RPC path, or "
                    f"reboot the bridge, and re-run")
        fs = _fault()
        if fs not in (None, int(FaultState.NONE)):
            problems.append(
                f"fault_state={_fault_name(fs)}, need NONE — a latch (run "
                f"--clear-errors first, or /clear_errors when the launch is up)")
        if problems:
            print("ABORT: preconditions not met:")
            for pb in problems:
                print(f"  • {pb}")
            return 2

        # ── stroke_cut: refuse BEFORE the hand bring-up (nothing commanded) ──────────────────
        # Plan from the freshest position read and print every refusal reason
        # at once. A refusal here leaves the hand exactly as found (the
        # bring-up below has not run). The plan is rebuilt from the position
        # after the bring-up and refused again there if it no longer fits.
        if args.stage == "stroke_cut":
            pre_start = _hand_pos()
            if pre_start is None:
                pre_start = start
            try:
                pre_plan = SC.plan_from_args(args, pre_start)
            except SC.StrokeCutRefusal as e:
                print(f"ABORT: stroke_cut refused from the baseline "
                      f"{pre_start:+.4f} rev (before the hand bring-up; "
                      f"nothing was commanded):")
                for r in e.reasons:
                    print(f"  • {r}")
                return 2
            for ln in SC.plan_lines(pre_plan, pre_start):
                _sc_say("pre-bring-up " + ln)

        # ── triangle / moving_gap: refuse BEFORE the hand bring-up (BUG-88) ──────
        # Same rule as stroke_cut: refusals happen before the Hand is energised.
        # Planned from a fresh position read, the baseline as fallback; the
        # envelope is re-checked after the bring-up below.
        if args.stage in ("triangle", "moving_gap"):
            tri_pre_start = _hand_pos()
            if tri_pre_start is None:
                tri_pre_start = start
            why_env = triangle_envelope_refusal(tri_pre_start, args.tri_span)
            if why_env is not None:
                print(f"ABORT: {args.stage} refused from "
                      f"{tri_pre_start:+.4f} rev (before the hand bring-up; "
                      f"nothing was commanded): {why_env}")
                return 2
            if args.tri_cut is not None:
                tc_pre, why_tc = plan_tri_cut(
                    tri_pre_start, args.tri_span, args.tri_speed, args.tri_cut,
                    args.tri_cut_cycle, float(hw.ODRIVE_HAND_POS_GAIN),
                    min(args.top_stop, SC.HAND_CLIP_REV))
                if why_tc is not None:
                    print(f"ABORT: triangle --tri-cut refused from "
                          f"{tri_pre_start:+.4f} rev (before the hand bring-up; "
                          f"nothing was commanded): {why_tc}")
                    return 2
                print("pre-bring-up " + tri_cut_plan_line(tc_pre))

        # ── Optional hand bring-up (mode + gains BEFORE closing the loop) ────
        if args.close_loop:
            print("hand bring-up: POSITION/PASSTHROUGH + gains → CLOSED_LOOP")
            rpc.call(int(RpcMethod.SET_CONTROLLER_MODE),
                     rpc_args.encode_set_controller_mode(
                         HAND, pc.ODRIVE_CONTROL_MODES['POSITION'],
                         pc.ODRIVE_INPUT_MODES['PASSTHROUGH']))
            rpc.call(int(RpcMethod.SET_POS_GAIN),
                     rpc_args.encode_set_pos_gain(HAND, hw.ODRIVE_HAND_POS_GAIN))
            rpc.call(int(RpcMethod.SET_VEL_GAINS),
                     rpc_args.encode_set_vel_gains(HAND, hw.ODRIVE_HAND_VEL_GAIN,
                                                   hw.ODRIVE_HAND_VEL_INT_GAIN))
            rpc.call(int(RpcMethod.SET_AXIS_STATE),
                     rpc_args.encode_set_axis_state(HAND, CLOSED_LOOP))
            time.sleep(0.5)
            # Verify the bring-up TOOK (mirrors teensy_setpoint_bench.py:326-335).
            # An RPC ack is the BRIDGE acking the CAN send, not the ODrive
            # entering CLOSED_LOOP: an axis with an active error, a missing
            # encoder index or a live undervoltage acks and stays in IDLE — the
            # same silent de-energised state the precondition block above
            # exists for, just reached one step later. The baseline printed at
            # startup is a PRE-bring-up snapshot and is never refreshed, so
            # re-read the cache; the 1→8 transition is itself a diag_changed()
            # trigger (telemetry.cpp:61), so a healthy bring-up resolves in
            # tens of ms and only a REAL failure spends the full poll.
            t_cl = time.time()
            while time.time() - t_cl < BRINGUP_VERIFY_S:
                dcl = _hand_diag()
                if dcl is not None and int(dcl.axis_state) == CLOSED_LOOP:
                    break
                time.sleep(0.05)
            dcl = _hand_diag()
            # Gate B gates on BOTH halves (2026-09-04 audit fix). The
            # `post-bring-up: … ENERGISED and holding` line below is what runbook
            # row 13 now instructs the operator to read as the sitting's POSITIVE
            # evidence, so it must never print with a live error latched — an
            # axis can report CLOSED_LOOP with active_errors set, and that line
            # would then certify exactly the condition it exists to refuse.
            bad_state = dcl is None or int(dcl.axis_state) != CLOSED_LOOP
            bad_err = dcl is not None and int(dcl.active_errors) != 0
            if bad_state or bad_err:
                if dcl is None:
                    why = "no DIAGNOSTIC arrived (axis_state and errors UNKNOWN)"
                else:
                    why = "; ".join(
                        ([f"axis_state={dcl.axis_state}, need CLOSED_LOOP={CLOSED_LOOP}"]
                         if bad_state else [])
                        + ([f"active_errors={dcl.active_errors}, need 0"]
                           if bad_err else []))
                print(f"ABORT: hand bring-up did not take — {why} after "
                      f"{BRINGUP_VERIFY_S:.0f} s (the RPC was acked by the BRIDGE, "
                      f"not by the ODrive: an axis with an active error, a missing "
                      f"encoder index or a live undervoltage acks and stays IDLE). "
                      f"Read the hand ODrive's errors on the console and clear them "
                      f"with --clear-errors before re-running.")
                return 2
            ep = _hand_pos()
            print(f"post-bring-up: axis_state={dcl.axis_state} "
                  f"(CLOSED_LOOP={CLOSED_LOOP})  active_errors={dcl.active_errors}  "
                  f"pos={'?' if ep is None else f'{ep:+.4f}'} rev — the hand is "
                  f"ENERGISED and holding")

        # ── Build the stage trajectory ───────────────────────────────────────
        start = _hand_pos()
        if args.stage == "hold":
            traj = Hold(start)
        elif args.stage in ("triangle", "moving_gap"):
            # moving_gap rides the SAME row-14 triangle — same envelope check,
            # and the firmware's whole coast past the falling edge is
            # v·HAND_COAST_S (0.0525 rev = 1.66 mm at the defaults), far inside
            # the margin this check already keeps off the 10.701 rev metal.
            # The post-bring-up RECHECK (the pre-bring-up check above ran from the
            # earlier read; the position can move on bring-up).
            why_env = triangle_envelope_refusal(start, args.tri_span)
            if why_env is not None:
                print(f"ABORT: {why_env} (post-bring-up position {start:+.4f} rev; "
                      f"the hand is CLOSED_LOOP and holding there)")
                return 2
            if args.stage == "triangle":
                # a TRUE hold until the arm-edge hand-back (see RECOVER_SLEW_*)
                traj = HoldThenTriangle(start, Triangle(start, args.tri_span,
                                                        args.tri_speed))
            else:
                traj = Triangle(start, args.tri_span, args.tri_speed)
            if args.tri_cut is not None:
                tri_cut, why_tc = plan_tri_cut(
                    start, args.tri_span, args.tri_speed, args.tri_cut,
                    args.tri_cut_cycle, float(hw.ODRIVE_HAND_POS_GAIN),
                    min(args.top_stop, SC.HAND_CLIP_REV))
                if why_tc is not None:
                    print(f"ABORT: {why_tc} (post-bring-up position {start:+.4f} "
                          f"rev; the hand is CLOSED_LOOP and holding there)")
                    return 2
                print(tri_cut_plan_line(tri_cut))
        elif args.stage == "stroke_cut":
            try:
                sc_plan = SC.plan_from_args(args, start)
            except SC.StrokeCutRefusal as e:
                print(f"ABORT: stroke_cut refused from the post-bring-up position "
                      f"{start:+.4f} rev (the hand is ENERGISED and holding there):")
                for r in e.reasons:
                    print(f"  • {r}")
                return 2
            for ln in SC.plan_lines(sc_plan, start):
                _sc_say(ln)
            args.duration = args.repeat * (sc_plan.cut * SEG_T + SC.SETTLE_S + 3.0)
            traj = Hold(start)
        else:                               # step / gap ride a hold
            traj = Hold(start)

        # ── The pump (production-in-the-loop) + the pinned leg hold ──────────
        pump = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV, num_legs=p.NUM_LEGS,
                            max_step_hand_rev=(float(hw.JB_TRAJ_HAND_VEL_LIMIT_RPS)
                                               * float(hw.JB_TRAJ_KNOT_DT_S)))
        tm = _telem()
        leg_rev = [float(tm.pos_rev[i]) for i in range(6)]
        mmrev = [float(x) for x in hw.GEOM_MM_TO_REV]
        leg_ext = [leg_rev[i] / mmrev[i] for i in range(6)]

        def frame(t, with_hand=True, hand_override=None):
            hp, hv = traj.sample(t)
            hp1, hv1 = traj.sample(t + SEG_T)
            hp2, _ = traj.sample(t + 2 * SEG_T)
            if hand_override is not None:
                hp = hp1 = hp2 = hand_override
                hv = hv1 = 0.0
            cmd = {'type': 'setpoint_cmd', 'seq': 0,
                   'ext_mm': leg_ext, 'pose_6dof': [0.0, 0.0, 170.0, 0.0, 0.0, 0.0],
                   'motor_rev': leg_rev, 'vel_mm_s': [0.0] * 6,
                   'cmd_next_mm': leg_ext, 'cmd_next2_mm': leg_ext,
                   'vel_next_mm_s': [0.0] * 6,
                   'torque_Nm': [0.0] * 6, 'acc_mm_s2': [0.0] * 6}
            if with_hand:
                cmd.update({'hand_rev': hp, 'hand_vel_rps': hv,
                            'hand_next_rev': hp1, 'hand_next2_rev': hp2,
                            'hand_next_vel_rps': hv1})
            return cmd

        def sched_cmd(epoch_us, kn=None):
            # The v8 scheduled frame (HAS_SCHED) — SC.sched_setpoint_cmd.
            return SC.sched_setpoint_cmd(leg_ext, leg_rev, epoch_us, kn)

        def hold_cmd():
            if args.stage != "stroke_cut":
                return frame(0.0)
            return sched_cmd((time.time() + SC_LEAD_S) * 1e6,
                             (start, 0.0, start, 0.0, start, 0.0, 0.0))

        # ── Continuous 40 Hz hold stream from BEFORE the arm to the loop ─────
        # 2026-09-02 review fix: the interactive path used to stop streaming at
        # input(), so by the time mpc_active rose the last setpoint was >250 ms
        # old and — with ever_cmd already set by the pre-stream — the firmware
        # latched SETPOINT_STALE at the arm edge, before the first loop frame. The
        # hold stream now runs in a BACKGROUND thread through the prompt AND
        # the arm-verify window (the production stream-then-arm contract), and
        # is joined just before the main loop takes the stream over — the pump
        # is never built from two threads at once.
        period = 1.0 / SETPOINT_HZ
        hold_stop = threading.Event()
        hold_state = {'err': None, 'sent': 0}

        def _hold_pump():
            nxt = time.monotonic()
            while not hold_stop.is_set():
                sph, whyh = pump.build(hold_cmd(), t_origin_us=int(time.time() * 1e6))
                if sph is None:
                    hold_state['err'] = whyh
                    return
                if args.stage == "stroke_cut" and not (int(sph.flags) & FLAG_HAS_SCHED):
                    hold_state['err'] = ("frame built WITHOUT HAS_SCHED — it would "
                                         "play on the legacy lane")
                    return
                client.send_stream(int(MsgType.SETPOINT), sph.pack())
                hold_state['sent'] += 1
                nxt += period
                lag = nxt - time.monotonic()
                if lag > 0:
                    time.sleep(lag)
                else:
                    nxt = time.monotonic()

        hold_thread = threading.Thread(target=_hold_pump, daemon=True)
        hold_thread.start()
        time.sleep(0.5)                     # ≥ 0.5 s of stream before arming
        if hold_state['err'] is not None:
            print(f"ABORT: pre-arm frame refused by the pump: {hold_state['err']}")
            hold_stop.set(); hold_thread.join(timeout=1.0); return 2

        if not args.arm:
            ans = input(f"ARM stage '{args.stage}' for {args.duration:.0f}s? "
                        f"E-stop in hand. [yes/NO] ")   # hold stream keeps running
            if ans.strip().lower() != "yes":
                hold_stop.set(); hold_thread.join(timeout=1.0)
                print("not armed; exiting."); return 0
        if hold_state['err'] is not None:
            print(f"ABORT: hold frame refused by the pump: {hold_state['err']}")
            hold_stop.set(); hold_thread.join(timeout=1.0); return 2
        client.set_heartbeat_flags(1)       # mpc_active=1 (stream still flowing)
        t_arm = time.time()
        while time.time() - t_arm < ARM_VERIFY_GRACE_S:
            hb = _hb()
            if hb is not None and (int(hb.flags) & _T2J_FLAG_MPC_ACTIVE):
                break
            time.sleep(0.05)
        else:
            print("ABORT: firmware never reported mpc_active — arm did not take.")
            client.set_heartbeat_flags(0)
            hold_stop.set(); hold_thread.join(timeout=1.0); return 2
        armed = True
        t_armed_mono = time.monotonic()     # the triangle hand-back's echo freshness bar
        hold_stop.set(); hold_thread.join(timeout=1.0)   # main loop takes over NOW
        print(f"ARMED — streaming (hold thread sent {hold_state['sent']} frames).")

        csv_path = args.csv or os.path.join(
            "/home/jetson/Desktop/Jugglebot/temp/logs",
            f"hand_stream_{args.stage}_"
            f"{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        csv_f = open(csv_path, "w", newline="")
        w = csv.writer(csv_f)
        # enc_age is the telemetry receive age the deviation belt extrapolates
        # the cached encoder forward by, and WITHOUT IT THE BELT IS NOT
        # RECONSTRUCTIBLE FROM THIS CSV. |cmd − (enc + vel·age)| carries a
        # vel·age term worth ~0.7 rev at the stroke's ~95 rev/s plateau against
        # a 1.5 rev bar, so an analyst re-deriving a run's deviation has to
        # SOLVE for age rather than read it — which is precisely what blocked
        # attributing the 0.5387 → 1.2348 rev stroke-deviation growth between
        # two runs of one stage in the 2026-09-04 sitting forensics.
        # pred_rev is APPENDED, never inserted: every column an analyst already
        # reads keeps its index, so a sitting-two CSV and a sitting-three CSV
        # parse with the same offsets. It carries the moving_gap stage's model
        # of the firmware target (hand_gap_target) on the withheld ticks and is
        # empty everywhere else — and on those ticks cmd_rev reads the literal
        # `withheld`, never a number, because logging a command the driver
        # deliberately did NOT send is exactly the fiction row 17 shipped on
        # 2026-09-04.
        w.writerow(["t", "cmd_rev", "enc_rev", "vel_rps", "echo_rev",
                    "fault", "lead_mask", "recon_mm", "axis_state", "enc_age",
                    "pred_rev", "iq_measured", "iq_setpoint"])
        # CacheDiag companion CSV — the T-H1 drop-episode instrument (1 Hz
        # windowed enc_frames deficits, the headroom runbook row-21 recipe).
        cd_path = csv_path[:-4] + "_cachediag.csv" if csv_path.endswith(".csv") \
            else csv_path + "_cachediag.csv"
        cd_f = open(cd_path, "w", newline="")
        wcd = csv.writer(cd_f)
        wcd.writerow(["t", "window_us", "samples"]
                     + [f"deficit_{i}" for i in range(7)]
                     + ["rx_depth_hwm_jb", "rx_cap_hits_jb", "t_local_us"])
        cd_stats = {'windows': 0, 'episodes': 0, 'worst': 0.0}

        def _drain_cd():
            with _lock:
                rows = _cache["cd_rows"]
                _cache["cd_rows"] = []
            for (mono, win_us, samples, deficits, hwm, cap, t_local) in rows:
                cd_stats['windows'] += 1
                seen = [x for x in deficits if x is not None]
                if seen:
                    worst = min(seen)
                    cd_stats['worst'] = min(cd_stats['worst'], worst)
                    if worst < CD_EPISODE_DEFICIT:
                        cd_stats['episodes'] += 1
                wcd.writerow([f"{mono - t_start_mono:.3f}", win_us, samples]
                             + ["" if x is None else f"{x:.1f}" for x in deficits]
                             + [hwm, cap, t_local])

        if args.stage == "stroke_cut":
            t_start_mono = time.monotonic()     # _drain_cd's time base
            rc = None
            try:
                rc = _run_stroke_cut(args, client, pump, sched_cmd, w, _drain_cd,
                                     sc_plan, start)
            finally:
                sc_report = (csv_path[:-4] if csv_path.endswith(".csv")
                             else csv_path) + "_report.json"
                try:
                    _write_sc_report(sc_report, args, sc_plan, rc)
                    print(f"stroke_cut report (verdicts, counters, plan): {sc_report}")
                except Exception as e:    # never mask the stage's own exit
                    print(f"WARNING: could not write {sc_report}: {e!r}")
            _drain_cd()
            print(f"  cachediag: {cd_stats['windows']} windows, "
                  f"{cd_stats['episodes']} episode(s) past {CD_EPISODE_DEFICIT:.0f}, "
                  f"worst deficit {cd_stats['worst']:.1f} frames")
            print(f"csv: {csv_path}")
            print(f"cachediag csv: {cd_path}")
            return rc

        # ── The streamed run ─────────────────────────────────────────────────
        t_start = time.time()               # wall — echoes time-align against this
        _iq_begin(t_start)                  # native-rate iq sidecar, same zero as t
        t_start_mono = time.monotonic()
        next_t = t_start
        max_dev = 0.0
        step_done = False
        pump_rejects_at_step = None
        gap_reentry_t = None                # gap: stage time the re-entry was first commanded
        gap_echo_ref = None                 # ... and the echo value it must move away from
        gap_echo_moved = False              # ... proven to have reached the wire
        # moving_gap state. mg_last_hand is the (wall, u0, v0) of the last
        # hand-BEARING send — the origin of the firmware's own knot clock, which
        # is the only clock the decay ladder ages against (leg_interp.cpp:696).
        idx = -1                            # streamed-frame index (the knot index)
        mg_last_hand = None
        mg_origin = None                    # mg_last_hand FROZEN at the falling edge —
                                            # mg_last_hand keeps advancing once the
                                            # stream resumes, so everything about the
                                            # gap must read this instead
        mg_samples = []                     # (g_s, echo, enc_ex, pred) per withheld tick
        mg_reentry_step = None              # planned(t_re) − the firmware's last gap target
        mg_gap_wall = None                  # MEASURED last-hand-knot → re-entry interval
        mg_lead_ticks = 0                   # ticks with lead_clamp_mask bit 6 set
        mg_ticks = 0                        # ticks sampled (the bit-6 denominator)
        tri_cut_hit = None                  # --tri-cut: (t, knot, vel, next knot) of the last frame
        while True:
            t = time.time() - t_start
            if t > args.duration:
                break
            idx += 1

            if args.stage == "triangle" and traj.t0 is None:
                # The arm-edge hand-back (RECOVER_SLEW_*): hold at start until
                # the firmware's recovery slew has handed the lane back, then
                # start the triangle clock on THIS frame.
                with _lock:
                    e_hb = _cache["echo"]
                    e_mono = _cache.get("echo_mono")
                fresh = e_mono is not None and e_mono >= t_armed_mono
                hb_step = tri_handback_step(t, start, e_hb, fresh)
                if hb_step == 'abort':
                    print(f"ABORT: the firmware's arm-edge recovery slew has not "
                          f"handed the Hand back {t:.2f} s after the arm: echo "
                          f"{float(e_hb[1]):+.4f} rev vs the held start "
                          f"{start:+.4f} rev (needs within "
                          f"{RECOVER_SLEW_DONE_EPS_REV} rev). The triangle was "
                          f"NOT started; the Hand only ever held.")
                    break
                if hb_step in ('go', 'go_unconfirmed'):
                    traj.t0 = t
                    print(f"triangle clock starts at stage t={t:.3f} s "
                          + ("(echo back on the start: the recovery slew handed back)"
                             if hb_step == 'go' else
                             f"(NO echo since the arm; started on the slew law "
                             f"alone after {TRI_HANDBACK_MAX_S:g} s, which covers "
                             f"an edge offset up to 1.4 rev)"))

            with_hand = True
            hand_override = None
            if args.stage == "gap":
                if args.gap_pre <= t < args.gap_pre + args.gap_s:
                    with_hand = False               # the falling edge
                elif t >= args.gap_pre + args.gap_s:
                    # Clamp BOTH ends (2026-09-03 audit fix): --gap-delta may be
                    # negative (±1.5 accepted), and a hand parked near 0 would
                    # otherwise command below the firmware's [0, 10.501] clip.
                    hand_override = min(max(start + args.gap_delta, 0.0),
                                        HAND_MAX_POS - HAND_MARGIN)
                    # Arm the re-entry proof on the FIRST re-entry tick: snapshot
                    # the echo the re-entry must move away from. Skipped for a
                    # re-entry too small to be distinguishable from a static echo
                    # (see GAP_ECHO_MOVE_REV's derivation).
                    if (gap_reentry_t is None
                            and abs(args.gap_delta) > 4.0 * GAP_ECHO_MOVE_REV):
                        if args.trip_guard:
                            print(f"trip-guard: expecting a firmware E-STOP "
                                  f"latch on axis 6 (hand) — watch "
                                  f"link/fault_state; fault_state != NONE from "
                                  f"the ARMED MAX_DEVIATION_HAND_REV "
                                  f"({MAX_DEVIATION_HAND_REV} rev) guard is the "
                                  f"expected trip. Recover with --clear-errors.")
                        with _lock:
                            e0 = _cache["echo"]
                        gap_reentry_t = t
                        gap_echo_ref = None if e0 is None else e0[1]
            mg_pred = None                  # moving_gap: the firmware's own target, modelled
            mg_g = None                     # ... and the hand knot age it was modelled at
            if args.stage == "moving_gap":
                with_hand = mg_plan.with_hand(idx)
                if not with_hand:
                    # The falling edge. NOTE hand_override stays None: the
                    # re-entry command is the triangle's own sample, so this
                    # stage cannot reproduce the 2026-09-04 dropped-override
                    # class by construction — there is no override to drop.
                    if mg_origin is None:
                        mg_origin = mg_last_hand    # freeze the gap's origin knot
                    if mg_origin is not None:
                        mg_g = time.time() - mg_origin[0]
                        mg_pred = hand_gap_target(
                            mg_origin[1], mg_origin[2], mg_g)[0]
                elif mg_plan.is_reentry(idx):
                    if mg_origin is None:
                        print("ABORT: moving_gap reached its re-entry knot with "
                              "no recorded falling-edge origin — the withheld "
                              "window never ran, so nothing about the gap can be "
                              "measured and the re-entry cannot be bounded "
                              "(fail closed)."); break
                    # ── The bounded re-entry, checked BEFORE it is commanded ──
                    # The resumed command is the CURRENT PLANNED position (the
                    # triangle never paused), so the step the firmware sees is
                    # planned(t) − its own decayed target. Predicted
                    # v·(fw_gap − HAND_COAST_S) = 0.0725 rev at the defaults.
                    # If it is larger than --reentry-max-rev the driver does NOT
                    # send that knot: the guard band is observe-first, so the
                    # firmware would NOT E-STOP (MAX_DEVIATION_HAND_REV 2.5 only
                    # counts a dev_over tick until `hand7 arm`), and the lead
                    # clamp would silently absorb anything up to 2.0 rev — i.e.
                    # nothing downstream refuses a step this driver got wrong.
                    # Fail closed here, and REPORT the number either way.
                    # The cached echo is up to ~10 ms stale (TELEM_RATE_HZ 100)
                    # and that costs NOTHING here: by the re-entry the lane's
                    # target has been frozen for ~115 ms at the shipped default,
                    # so a stale sample of a static value is the same value.
                    with _lock:
                        e0 = _cache["echo"]
                    if e0 is None:
                        print("ABORT: no hand echo cached at the moving_gap "
                              "re-entry — the firmware's decayed target is "
                              "unknown, so the re-entry step cannot be bounded "
                              "before commanding it (fail closed)."); break
                    mg_gap_wall = time.time() - mg_origin[0]
                    mg_reentry_step = traj.sample(t)[0] - e0[1]
                    if abs(mg_reentry_step) > args.reentry_max_rev:
                        print(f"ABORT: moving_gap re-entry step "
                              f"{mg_reentry_step:+.4f} rev "
                              f"({mg_reentry_step * MM_PER_REV:+.2f} mm) exceeds "
                              f"--reentry-max-rev {args.reentry_max_rev:.3f} — "
                              f"NOT commanded. planned={traj.sample(t)[0]:+.4f} "
                              f"vs firmware target {e0[1]:+.4f}. Predicted "
                              f"{(mg_origin[2] * (mg_plan.fw_gap_s - HAND_COAST_S)):+.4f}"
                              f" rev; a step this far off means the lane did NOT "
                              f"wind down as leg_interp.cpp:701-748 says it "
                              f"must, which is the finding — log it, do not "
                              f"widen the bar."); break
                    gap_reentry_t = t
                    gap_echo_ref = e0[1]
            if args.stage == "step" and not step_done and t >= 3.0:
                # ONE deliberately-oversized knot: the pump MUST refuse it.
                bad = frame(t, hand_override=None)
                bad['hand_rev'] = start + args.step_rev
                bad['hand_next_rev'] = start + args.step_rev
                bad['hand_next2_rev'] = start + args.step_rev
                bad['hand_next_vel_rps'] = 0.0
                before = pump.frames_rejected
                spx, whyx = pump.build(bad, t_origin_us=int(time.time() * 1e6))
                step_done = True
                pump_rejects_at_step = (spx is None, whyx,
                                        pump.frames_rejected - before)
                print(f"step probe: pump refused={spx is None} reason={whyx!r}")
                # nothing sent for this knot — the hold continues below.

            # hand_override MUST reach frame() (2026-09-04 fix). ROOT CAUSE: it
            # was computed above and consumed below — the CSV's cmd_rev column
            # and the deviation belt both read it — but was never passed HERE, so
            # the gap stage streamed a constant Hold while the CSV logged a
            # re-entry that never happened and the belt compared against that
            # phantom. It failed SILENTLY because the phantom's deviation is
            # |gap_delta| and the gap belt is |gap_delta| + 0.5: the fiction sits
            # under the stage's own bar. Measured cost, 2026-09-04: echo frozen
            # bit-identical at 0.00018 rev for all 1200 rows and 0.017 mm of
            # encoder excursion, against a logged 1.0 rev step.
            cmd_t = frame(t, with_hand=with_hand, hand_override=hand_override)
            sp, why = pump.build(cmd_t, t_origin_us=int(time.time() * 1e6))
            if sp is None:
                print(f"ABORT: pump refused a stage frame: {why}"); break
            client.send_stream(int(MsgType.SETPOINT), sp.pack())
            if (tri_cut is not None and traj.t0 is not None
                    and t - traj.t0 >= tri_cut['t_cut']):
                # The automated cut (BUG-105): this frame was the last one.
                # Leave the loop BEFORE anything else (no belt read, no CSV
                # row, no further frame) and disarm at once below; this is
                # what a Ctrl-C landing straight after this send does.
                tri_cut_hit = (t - traj.t0, float(cmd_t['hand_rev']),
                               float(cmd_t['hand_vel_rps']),
                               float(cmd_t['hand_next_rev']))
                break
            if args.stage == "moving_gap" and with_hand:
                # The origin of the firmware's hand knot clock: (send wall, u0,
                # v0) of the last HAND-BEARING frame. Stamped after the send, so
                # the model's g omits only the uplink (~1-1.5 ms, < 0.001 rev at
                # the bench speed — an order below every bar in the criteria).
                mg_last_hand = (time.time(),) + traj.sample(t)

            # belts + logging (10 Hz worth of work at 40 Hz cost is fine)
            tm_snap, enc_age = _telem_with_age()
            enc = None if tm_snap is None else float(tm_snap.pos_rev[HAND])
            encv = 0.0 if tm_snap is None else float(tm_snap.vel_rps[HAND])
            cmd_now = traj.sample(t)[0] if hand_override is None else hand_override
            # Inside a moving_gap the belt's honest reference is the FIRMWARE's
            # own decayed target, not the planned triangle the driver is
            # deliberately withholding: comparing against the plan would treat
            # v·(gap − HAND_COAST_S) of SANCTIONED divergence as tracking error.
            belt_ref = cmd_now if mg_pred is None else mg_pred
            enc_ex = None if enc is None else enc + encv * enc_age
            if enc is not None and (with_hand or mg_pred is not None):
                # Velocity-compensated belt (2026-09-02 review fix), mirroring
                # the firmware residual: extrapolate the cached encoder forward
                # by its receive age before comparing. A static |cmd − enc|
                # against a 10-45 ms-stale cache reads ~0.95-4.3 rev of pure
                # latency at the stroke's ~95 rev/s plateau — the exact
                # static-bound arithmetic Phase 0 Decision 4 rejected for the
                # firmware guard — and would abort a HEALTHY stroke (a
                # commanded stop into a fast hand).
                dev = abs(belt_ref - enc_ex)
                max_dev = max(max_dev, dev)
                if dev > args.max_dev:
                    if args.trip_guard:
                        v = evaluate_trip_guard(False)
                        print(f"{v['verdict']}: {v['detail']} — the driver belt "
                              f"|{belt_ref:.3f} - ({enc:.3f} + "
                              f"{encv:.1f}·{enc_age * 1e3:.0f}ms)| = {dev:.3f} "
                              f"rev > {args.max_dev} caught it instead")
                    else:
                        print(f"ABORT: driver deviation belt |{belt_ref:.3f} - "
                              f"({enc:.3f} + {encv:.1f}·{enc_age * 1e3:.0f}ms)| "
                              f"= {dev:.3f} rev > {args.max_dev}"
                              f"{' (ref = the modelled gap target)' if mg_pred is not None else ''}")
                    break
            fs = _fault()
            if fs not in (None, int(FaultState.NONE)):
                if args.trip_guard:
                    v = evaluate_trip_guard(True, _fault_name(fs))
                    print(f"{v['verdict']}: {v['detail']} — disarming.")
                else:
                    print(f"ABORT: firmware fault {_fault_name(fs)} — disarming.")
                # Trip trio (2026-09-03 audit fix): with the launch DOWN the
                # HeartbeatT2J latch snapshot is the ONLY surface that carries
                # an armed MAX_DEVIATION trip's own exceed-tick residuals —
                # the [hand7] dev_cmd/dev_fb pair is the BOOT-CUMULATIVE worst
                # tick, which can predate the trip by a whole observe block.
                # The latch persists until CLEAR_ERRORS, so the cached
                # heartbeat cannot lose it; leg 0xFF = no MAX_DEVIATION latch
                # (some other fault tripped).
                hb_snap = _hb()
                if hb_snap is not None:
                    print(f"  max_dev latch: leg={int(hb_snap.max_dev_leg)} "
                          f"dev={float(hb_snap.max_dev_value):+.4f} rev  "
                          f"u0={float(hb_snap.max_dev_u0):+.4f}  "
                          f"enc={float(hb_snap.max_dev_enc):+.4f}  "
                          f"(leg 255 = not a MAX_DEVIATION trip)")
                break
            # Mid-stage energisation check (2026-09-04 audit fix): the
            # precondition block and the --close-loop verification are both
            # ENTRY-only, and nothing re-read axis_state after them — not across
            # the UNBOUNDED interactive ARM prompt, not during the run. A hand
            # that drops to IDLE mid-stage makes a `hold` produce zero deviation,
            # so the belt never fires and T-H1 passes on a dead axis again, one
            # step later. Cached read; a state change is itself a diag_changed()
            # trigger, so the verdict lands within a refresh.
            dlive = _hand_diag()
            if dlive is not None and int(dlive.axis_state) != CLOSED_LOOP:
                print(f"ABORT: hand left CLOSED_LOOP mid-stage — axis_state={dlive.axis_state}, "
                      f"active_errors={dlive.active_errors}; every reading after this point is a "
                      f"de-energised axis (the 2026-09-03 class, one step later)"); break
            hb = _hb()
            with _lock:
                echo = _cache["echo"]
            # Did the gap re-entry actually reach the wire? (2026-09-04 fix, the
            # POSITIVE half.) A dropped hand_override is invisible to every other
            # belt in this loop — the deviation belt compares the phantom against
            # itself — so the one surface that can tell a tracked re-entry from an
            # unsent one is the firmware's own echo. See GAP_ECHO_MOVE_REV.
            #   moving_gap re-uses the same 0.05 rev threshold, and the reason it
            #   still holds there is worth stating rather than assuming: the
            #   pre-re-entry echo is static only BECAUSE the lane decayed (that
            #   IS criterion G2), and the post-re-entry echo keeps advancing at
            #   the triangle speed, so the two are separated by ≥ the 0.0725 rev
            #   re-entry step within one knot. The check is therefore NECESSARY
            #   here but SUFFICIENT only alongside G2: if G2 fails the lane was
            #   still coasting and a moving echo proves nothing — which is why
            #   the stage reports the criteria rather than resting on this abort.
            if gap_reentry_t is not None and not gap_echo_moved:
                cur = None if echo is None else echo[1]
                if (cur is not None and gap_echo_ref is not None
                        and abs(cur - gap_echo_ref) > GAP_ECHO_MOVE_REV):
                    gap_echo_moved = True
                elif t > gap_reentry_t + GAP_ECHO_DEADLINE_S:
                    print(f"ABORT: the gap re-entry never reached the wire — the hand "
                          f"echo has not moved {GAP_ECHO_DEADLINE_S:.2f} s after the "
                          f"re-entry knot. Observed echo "
                          f"{'none' if cur is None else f'{cur:+.5f} rev'} vs "
                          f"{'none' if gap_echo_ref is None else f'{gap_echo_ref:+.5f} rev'}"
                          f" pre-re-entry; expected > {GAP_ECHO_MOVE_REV:.3f} rev of "
                          f"movement for a commanded "
                          f"{(args.gap_delta if args.stage == 'gap' else (mg_reentry_step or 0.0)):+.3f}"
                          f" rev step. "
                          f"The echo re-sources from axes[6].target_pos_rev and is "
                          f"emitted only when the interp TXed, so a re-entry that "
                          f"reached the firmware MUST move it: this stage has measured "
                          f"NOTHING and its CSV logs a re-entry that never happened. "
                          f"REMEDY: read [hand7] — lane=active with sent= climbing "
                          f"means the knot reached the firmware and the driver dropped "
                          f"hand_override on the way to frame() again (the 2026-09-04 "
                          f"defect)."
                          + ("" if args.stage != "moving_gap" else
                             " For moving_gap there is no hand_override to drop, so"
                             " sent= is the whole differential."));
                    break
            if args.stage == "moving_gap":
                # The lead-clamp read (G5) and the gap trace (G1-G3). The mask is
                # sampled at 40 Hz off a 500 Hz flag, so this is a SAMPLE, never a
                # duty — the duty is the [hand7] `lead` DELTA across the stage,
                # which is console-only and which the runbook brackets.
                if hb is not None:
                    mg_ticks += 1
                    if int(hb.lead_clamp_mask) & 0x40:
                        mg_lead_ticks += 1
                if mg_pred is not None:
                    mg_samples.append((mg_g,
                                       None if echo is None else echo[1],
                                       enc_ex, mg_pred))
            # recon_mm (the legacy stroke stage's TIME-ALIGNED reconstruction
            # error) is always empty now that the stroke stage is gone — kept
            # as a CSV column, never removed, so a sitting-two/-three CSV keeps
            # its offsets (the "APPENDED, never inserted" convention below).
            recon = None
            w.writerow([f"{t:.3f}",
                        # `withheld`, not a number, on a moving_gap tick whose
                        # frame carried no hand channel — the CSV must never
                        # state a command that was not sent (row 17,
                        # 2026-09-04). Scoped to the new stage: the `gap`
                        # stage's hand-less window rides a Hold, where cmd_now
                        # IS the last commanded position, and its CSV format is
                        # already the subject of sitting-two analysis.
                        "withheld" if mg_pred is not None else f"{cmd_now:.5f}",
                        "" if enc is None else f"{enc:.5f}",
                        "" if tm_snap is None else f"{encv:.3f}",
                        "" if echo is None else f"{echo[1]:.5f}",
                        "" if fs is None else fs,
                        "" if hb is None else int(hb.lead_clamp_mask),
                        "" if recon is None else f"{recon:.2f}",
                        # live cached axis_state — empty until a DIAGNOSTIC has
                        # arrived, same convention as echo_rev / recon_mm. The
                        # energisation record is then auditable after the fact.
                        "" if dlive is None else int(dlive.axis_state),
                        # the belt's own age term (see the header comment).
                        # Empty on the same convention when no telemetry is
                        # cached — _telem_with_age() returns 0.0 there, which
                        # would otherwise log as a REAL zero-age reading.
                        # µs resolution: at 95 rev/s that is 1e-4 rev, below
                        # the 5th decimal enc_rev is logged to, so the belt
                        # re-derives exactly from this row.
                        "" if tm_snap is None else f"{enc_age:.6f}",
                        # pred_rev — the modelled firmware target, populated on
                        # moving_gap's withheld ticks only (empty elsewhere).
                        "" if mg_pred is None else f"{mg_pred:.5f}",
                        # iq_measured / iq_setpoint (A): the cached axis-6
                        # DIAGNOSTIC's q-axis current, APPENDED last (BUG-41).
                        # A cached telemetry sample taken as-is, never
                        # interpolated: new roughly every 9-10 ms, so a 25 ms
                        # row repeats or skips samples. FROZEN outside closed
                        # loop (axis_state 8). Empty until one has arrived.
                        "" if dlive is None else f"{float(dlive.iq_measured):.4f}",
                        "" if dlive is None else f"{float(dlive.iq_setpoint):.4f}"])
            _drain_cd()                     # 1 Hz CacheDiag rows → companion CSV

            next_t += period
            lag = next_t - time.time()
            if lag > 0:
                time.sleep(lag)

        tri_cut_lines = None
        if tri_cut_hit is not None:
            # The echo cached BEFORE the disarm leaves (the lane's command as
            # of the last streamed frame the telemetry has reported).
            with _lock:
                echo_pre = _cache["echo"]
            # The same single call main()'s finally makes on a Ctrl-C, made
            # now: the heartbeat thread carries DISARMED from its next tick.
            client.set_heartbeat_flags(0)
            if args.tri_cut_disarm == "now":
                # --tri-cut-disarm now: one DISARMED heartbeat at once, so the
                # disarm does not wait 0-100 ms for the thread. The thread's
                # flags are already 0, so every later heartbeat agrees with it.
                client.send_heartbeat(flags=0)
            armed = False                   # the finally must not disarm twice
            tri_cut_lines = _tri_cut_observe(tri_cut, tri_cut_hit,
                                             echo_pre=echo_pre,
                                             disarm=args.tri_cut_disarm)
        elif tri_cut is not None:
            print(f"tri-cut: the cut NEVER happened (the stage ended before "
                  f"t={tri_cut['t_cut']:.3f} s); nothing was measured.")
        # ── Report ───────────────────────────────────────────────────────────
        _drain_cd()
        print(f"stage '{args.stage}' done: max |cmd−(enc+vel·age)| = {max_dev:.4f} rev "
              f"({max_dev * MM_PER_REV:.2f} mm)  [belt {args.max_dev} rev]")
        if args.stage == "step":
            print(f"  step probe result: {pump_rejects_at_step}")
        if args.stage == "moving_gap":
            if mg_origin is None:
                print("  moving_gap: the stage never reached its falling edge — "
                      "no verdict.")
            else:
                v0 = mg_origin[2]
                print(f"  moving_gap: falling edge at knot {mg_plan.first} "
                      f"(t≈{mg_plan.first * SEG_T:.2f} s), {mg_plan.n} knots "
                      f"withheld ⇒ a {mg_plan.fw_gap_s * 1e3:.0f} ms firmware "
                      f"gap against a {HAND_WINDDOWN_S * 1e3:.0f} ms wind-down "
                      f"(MEASURED "
                      f"{'n/a' if mg_gap_wall is None else f'{mg_gap_wall * 1e3:.1f} ms'}"
                      f"); knot velocity {v0:+.3f} rev/s, {len(mg_samples)} gap "
                      f"samples.")
                print(f"  PREDICTION under test (leg_interp.cpp:701-748, "
                      f"accel = jerk = 0): the firmware's own target coasts "
                      f"{v0 * HAND_COAST_S:+.4f} rev "
                      f"({v0 * HAND_COAST_S * MM_PER_REV:+.2f} mm) past the last "
                      f"knot and then FREEZES — against "
                      f"{v0 * SEG_T:+.4f} rev if it held the Mode-1 endpoint "
                      f"(forbidden) and {v0 * mg_plan.fw_gap_s:+.4f} rev if it "
                      f"never wound down.")
                for c in evaluate_moving_gap(
                        mg_samples, mg_origin[1], v0, mg_plan.fw_gap_s,
                        mg_reentry_step, mg_lead_ticks, mg_ticks,
                        reentry_bar_rev=args.reentry_max_rev):
                    print(f"    {c['id']} {c['verdict']:<4} {c['name']}: "
                          f"{c['detail']}")
                print("  [hand7] is CONSOLE-ONLY and has no runtime reset: "
                      "bracket the console capture either side of this stage "
                      "and DIFFERENCE lead / dev_over / dev_max / sent / "
                      "unseen / stale. Absolutes are boot-cumulative and, for "
                      "lead/dev_over, gated wrong until the FW 18 fix.")
        print(f"  cachediag: {cd_stats['windows']} windows, "
              f"{cd_stats['episodes']} episode(s) past {CD_EPISODE_DEFICIT:.0f}, "
              f"worst deficit {cd_stats['worst']:.1f} frames "
              f"(row-21 recipe; clean baseline −3.6 ± 10.3)")
        hb = _hb()
        if hb is not None and int(hb.lead_clamp_mask) & 0x40:
            print("  ⚠ hand lead clamp engaged on the LAST tick — read the [hand7] "
                  "lead= counter; non-zero duty during a throw is a hard abort.")
        if tri_cut_lines is not None:
            for ln in tri_cut_lines:
                print(ln)
            # The verdict lines exist nowhere else: the CSV stops at the cut. Keep them
            # beside it, so a debrief reads them from a file (Sitting 2026-11-23: the
            # offsets were on the terminal only and the owner had to paste them).
            report_path = os.path.splitext(str(csv_path))[0] + "_tricut.txt"
            try:
                with open(report_path, "w") as fh:
                    fh.write("\n".join(tri_cut_lines) + "\n")
                print(f"tri-cut report: {report_path}")
            except OSError as e:
                print(f"tri-cut report NOT saved ({e}); copy the lines above")
        print(f"csv: {csv_path}")
        print(f"cachediag csv: {cd_path}")
        if tri_cut is not None and tri_cut_hit is None:
            return 2
        return 0
    finally:
        if armed:
            client.set_heartbeat_flags(0)   # disarm — firmware gates output off
            time.sleep(0.2)
        # Native-rate iq sidecar: written AFTER the stage, never inside the loop.
        iq_rows, iq_t0 = _iq_take()
        if csv_path and iq_t0 is not None:
            try:
                iq_path = iq_sidecar_path(csv_path)
                print(iq_sidecar_line(iq_path, *write_iq_sidecar(iq_path, iq_rows, iq_t0)))
            except Exception as e:      # never mask the stage's own exit
                print(f"WARNING: could not write the iq sidecar: {e!r}")
        if csv_f:
            csv_f.close()
        if cd_f:
            cd_f.close()
        rpc.close()
        client.stop()


# ── --stage stall: the link adapter for hand_stall_stage.run_stall (BUG-123) ──

class _StallBenchIO:
    """Every link, USB and clock call the stall stage makes, in one place.

    The bring-up is the same raw sequence ``--close-loop`` sends (no ladder runs, so
    the ladder's own 25 A guard is never armed and the FW 48 lane guard owns the Hand
    from the first sample). The USB link is used ONLY to READ the drive's limits."""

    def __init__(self, args, rpc, client):
        self.args, self.rpc, self.client = args, rpc, client
        self._odrv = None
        self._pump = None
        self._legs = None
        self._hold_stop = None
        self._hold_thread = None

    # -- reads --
    def preflight(self):
        d = _wait_hand_diag()
        fs = _fault()
        return dict(fw=_fw_version(), fault=fs,
                    fault_name=None if fs is None else _fault_name(fs),
                    axis_state=None if d is None else int(d.axis_state),
                    active_errors=None if d is None else int(d.active_errors),
                    flags=0 if d is None else int(d.flags),
                    temp_motor=None if d is None else float(d.temp_motor),
                    temp_fet=None if d is None else float(d.temp_fet),
                    pos=_hand_pos())

    def read_limits(self):
        if self._odrv is None:
            import odrive   # the bench home's USB link (bench_hand_frame_bench.py)
            self._odrv = odrive.find_sync(timeout=10.0)
        a = self._odrv.axis0
        return float(a.controller.config.vel_limit), float(a.config.motor.current_soft_max)

    def pos(self):
        return _hand_pos()

    def sample(self):
        tm, age = _telem_with_age()
        d = _hand_diag()
        return ST.Sample(
            pos=None if tm is None else float(tm.pos_rev[HAND]),
            vel=None if tm is None else float(tm.vel_rps[HAND]),
            telem_age=float("inf") if tm is None else age,
            iq_meas=0.0 if d is None else float(d.iq_measured),
            iq_set=0.0 if d is None else float(d.iq_setpoint),
            axis_state=None if d is None else int(d.axis_state),
            flags=0 if d is None else int(d.flags),
            fault=_fault(),
            temp_motor=None if d is None else float(d.temp_motor))

    def confirm(self, text):
        return True if self.args.arm else input(text).strip().lower() == "yes"

    def clock(self):
        return time.monotonic()

    def sleep(self, s):
        time.sleep(s)

    # -- writes --
    def set_limits(self, vel, curr):
        self.rpc.call(int(RpcMethod.SET_VEL_CURR_LIMITS),
                      rpc_args.encode_set_vel_curr_limits(HAND, vel, curr))

    def set_abs_pos(self, p_rev):
        self.rpc.call(int(RpcMethod.SET_ABSOLUTE_POSITION),
                      rpc_args.encode_set_absolute_position(HAND, p_rev))

    def idle_once(self, timeout):
        try:
            self.rpc.call(int(RpcMethod.SET_AXIS_STATE),
                          rpc_args.encode_set_axis_state(HAND, ST.AXIS_IDLE),
                          timeout=timeout, retries=0)
            return True
        except RpcError:
            return False

    def bring_up(self):
        print("hand bring-up (stall): POSITION/PASSTHROUGH + gains -> CLOSED_LOOP")
        self.rpc.call(int(RpcMethod.SET_CONTROLLER_MODE),
                      rpc_args.encode_set_controller_mode(
                          HAND, pc.ODRIVE_CONTROL_MODES['POSITION'],
                          pc.ODRIVE_INPUT_MODES['PASSTHROUGH']))
        self.rpc.call(int(RpcMethod.SET_POS_GAIN),
                      rpc_args.encode_set_pos_gain(HAND, hw.ODRIVE_HAND_POS_GAIN))
        self.rpc.call(int(RpcMethod.SET_VEL_GAINS),
                      rpc_args.encode_set_vel_gains(HAND, hw.ODRIVE_HAND_VEL_GAIN,
                                                    hw.ODRIVE_HAND_VEL_INT_GAIN))
        self.rpc.call(int(RpcMethod.SET_AXIS_STATE),
                      rpc_args.encode_set_axis_state(HAND, CLOSED_LOOP))
        t0 = time.time()
        while time.time() - t0 < BRINGUP_VERIFY_S:
            d = _hand_diag()
            if d is not None and int(d.axis_state) == CLOSED_LOOP:
                break
            time.sleep(0.05)
        d = _hand_diag()
        if d is None or int(d.axis_state) != CLOSED_LOOP or int(d.active_errors) != 0:
            return False, (f"axis_state={None if d is None else d.axis_state} "
                           f"active_errors={None if d is None else d.active_errors} "
                           f"after {BRINGUP_VERIFY_S:.0f} s")
        return True, None

    def _frame(self, traj, t):
        leg_ext, leg_rev = self._legs
        hp, hv = traj.sample(t)
        hp1, hv1 = traj.sample(t + SEG_T)
        hp2, _ = traj.sample(t + 2 * SEG_T)
        return {'type': 'setpoint_cmd', 'seq': 0,
                'ext_mm': leg_ext, 'pose_6dof': [0.0, 0.0, 170.0, 0.0, 0.0, 0.0],
                'motor_rev': leg_rev, 'vel_mm_s': [0.0] * 6,
                'cmd_next_mm': leg_ext, 'cmd_next2_mm': leg_ext,
                'vel_next_mm_s': [0.0] * 6,
                'torque_Nm': [0.0] * 6, 'acc_mm_s2': [0.0] * 6,
                'hand_rev': hp, 'hand_vel_rps': hv,
                'hand_next_rev': hp1, 'hand_next2_rev': hp2,
                'hand_next_vel_rps': hv1}

    def send(self, traj, t):
        sp, why = self._pump.build(self._frame(traj, t), t_origin_us=int(time.time() * 1e6))
        if sp is None:
            raise RuntimeError(f"pump refused a stall frame: {why}")
        self.client.send_stream(int(MsgType.SETPOINT), sp.pack())

    def arm(self, hold_pos):
        """Stream a hold at ``hold_pos``, then raise mpc_active and verify it (stream-then-arm)."""
        self._pump = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV, num_legs=p.NUM_LEGS,
                                  max_step_hand_rev=(float(hw.JB_TRAJ_HAND_VEL_LIMIT_RPS)
                                                     * float(hw.JB_TRAJ_KNOT_DT_S)))
        tm = _telem()
        leg_rev = [float(tm.pos_rev[i]) for i in range(6)]
        mmrev = [float(x) for x in hw.GEOM_MM_TO_REV]
        self._legs = ([leg_rev[i] / mmrev[i] for i in range(6)], leg_rev)
        hold = ST.StallRamp(hold_pos, hold_pos, 1.0)
        self._hold_stop = threading.Event()
        err = {'why': None}

        def _pump_hold():
            nxt = time.monotonic()
            while not self._hold_stop.is_set():
                try:
                    self.send(hold, 0.0)
                except Exception as e:  # noqa: BLE001
                    err['why'] = repr(e)
                    return
                nxt += 1.0 / SETPOINT_HZ
                time.sleep(max(0.0, nxt - time.monotonic()))

        self._hold_thread = threading.Thread(target=_pump_hold, daemon=True)
        self._hold_thread.start()
        time.sleep(0.5)
        if err['why'] is None:
            self.client.set_heartbeat_flags(1)
            t0 = time.time()
            while time.time() - t0 < ARM_VERIFY_GRACE_S:
                hb = _hb()
                if hb is not None and (int(hb.flags) & _T2J_FLAG_MPC_ACTIVE):
                    break
                time.sleep(0.05)
            else:
                err['why'] = "the firmware never reported mpc_active"
        self._stop_hold()
        return err['why'] is None, err['why']

    def _stop_hold(self):
        if self._hold_stop is not None:
            self._hold_stop.set()
            self._hold_thread.join(timeout=1.0)
            self._hold_stop = None

    def disarm(self):
        """Stop the hold stream, disarm, and WAIT for the bridge to report disarmed.

        can-bridge FW 52 (BUG-99 D1) refuses SET_ABSOLUTE_POSITION (the frame restore
        in hand_stall_stage._finish) while Armed, and set_heartbeat_flags(0) only
        stages the disarm for the next 10 Hz heartbeat: without the wait the restore
        can meet the bridge's stale Armed bit and be refused. Bounded; on a timeout it
        says so and returns (the restore then reports its own refusal, loudly)."""
        self._stop_hold()
        self.client.set_heartbeat_flags(0)
        t0 = time.time()
        while time.time() - t0 < DISARM_VERIFY_S:
            hb = _hb()
            if hb is None or not (int(hb.flags) & _T2J_FLAG_MPC_ACTIVE):
                return
            time.sleep(0.02)
        print(f"WARNING: the bridge still reports Armed {DISARM_VERIFY_S:.1f} s after the "
              f"disarm; FW 52 (BUG-99) refuses the encoder frame restore while Armed")

    def hand_move_probe(self, target):
        """A Hand ladder to where the Hand rests; it must be REFUSED while latched."""
        try:
            self.rpc.call(int(RpcMethod.HAND_MOVE_TO),
                          rpc_args.encode_hand_move_to(target, ST.PROBE_VEL_RPS),
                          timeout=0.3, retries=0)
            return "accepted (answered OK)"
        except RpcTimeout:
            return "accepted (deferred: no refusal within 0.3 s)"
        except RpcError as e:
            try:
                name = RpcStatus(e.status).name
            except ValueError:
                name = str(e.status)
            return f"refused: {name}"


def _stall_main(args, rpc, client):
    cfg = ST.StallConfig(limit_a=args.stall_current_limit, target_rev=args.stall_target,
                         speed_rps=args.stall_speed)
    return ST.run_stall(_StallBenchIO(args, rpc, client), cfg)


if __name__ == "__main__":
    raise SystemExit(main())
