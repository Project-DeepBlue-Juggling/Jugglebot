#!/usr/bin/env python3
"""Hash-cached host build of the native firmware test binaries.

Compiles the REAL safety-critical firmware (`fault_machine.cpp`, `leg_interp.cpp`)
on the build host behind the ~10-line HAL shims + the fake HAL, and links the
per-module test drivers (which `#include` the .cpp to reach its file-statics).
The build is:

  * Deterministic — fixed flags, same sources → byte-identical binaries.
  * Hash-cached — a stamp over every source's CONTENTS + the flag string + the
    g++ version. Unchanged sources → zero recompilation (so `pytest tests/ -q`
    pays the ~10 s build only when the firmware or the harness actually changes).
  * g++-gated — `have_gpp()` lets the pytest wrapper degrade to *skipped* (not
    red) on a host without a compiler. The Jetson run is authoritative.

No .cpp is ever both #included AND linked-as-object in the same binary (the rule
that avoids ODR clashes):
  * test_fault_machine #includes fault_machine.cpp AND leg_interp.cpp (the two
    share no symbol names, so one TU is ODR-clean) — so it can drive the static
    interp_isr() to complete a stow and assert the fault machine's terminal-IDLE
    handling (deferred-stow invariant 5) as a COMPILED assertion. Both .cpp are
    #included once; neither is also linked as an object.
  * test_leg_interp    #includes leg_interp.cpp (does NOT link leg_interp.o)

Importable (the pytest wrapper calls build_all()) and runnable
(`python build.py` to build, `python build.py --golden <path>` to emit goldens).
"""

from __future__ import annotations

import fcntl
import hashlib
import shutil
import subprocess
import sys
from pathlib import Path

NATIVE_DIR = Path(__file__).resolve().parent
SHIM_DIR = NATIVE_DIR / "hal_shims"
REPO_ROOT = NATIVE_DIR.parents[2]
FIRMWARE_DIR = REPO_ROOT / "ros_ws" / "src" / "jugglebot" / "Teensy_code_canbridge"
PLATFORM_DIR = REPO_ROOT / "ros_ws" / "src" / "jugglebot" / "Teensy_code_platform"
PLATFORM_HAND_FAN = PLATFORM_DIR / "hand_fan.h"
PLATFORM_LOOP_SERVICE = PLATFORM_DIR / "loop_service.h"
PLATFORM_IMU_HEADERS = [PLATFORM_DIR / "imu_capture.h", PLATFORM_DIR / "imu_proto.h", PLATFORM_DIR / "imu_service.h",
                        PLATFORM_DIR / "protocol_config.h",
                        PLATFORM_DIR / "icm42688.h", PLATFORM_DIR / "icm42688.cpp"]
# All runtime build artifacts live under temp/ (gitignored), per the repo rule.
CACHE_DIR = REPO_ROOT / "temp" / "firmware_native"

# Fixed, reproducible flags. Exceptions/RTTI are ENABLED (doctest uses them); the
# compiled firmware TUs neither throw nor use RTTI, so this does not change their
# behaviour. -Wno-unused-function silences firmware helpers unused in a test TU.
FLAGS = ["-std=c++17", "-O2", "-Wall", "-Wno-unused-function", "-pthread"]   # -pthread: the IMU ring producer/consumer stress
INCLUDES = ["-I", str(SHIM_DIR), "-I", str(NATIVE_DIR), "-I", str(FIRMWARE_DIR)]

# Shared firmware/HAL objects compiled once and linked per binary. leg_interp is
# NOT here: it is #included by both drivers (so they reach its file-statics +
# static interp_isr), never linked as an object.
_OBJECTS = {
    "axis_state":        FIRMWARE_DIR / "axis_state.cpp",
    "ball_butler_state": FIRMWARE_DIR / "ball_butler_state.cpp",
    "fake_hal":          NATIVE_DIR / "fake_hal.cpp",
    # The Platform Teensy's ICM-42688 driver, compiled against the Wire fake (hal_shims/Wire.h).
    "icm42688":          PLATFORM_DIR / "icm42688.cpp",
    # Cold-start move drivers (homing/activate/deactivate): a SEPARATE self-contained fake HAL (never linked
    # alongside fake_hal.o) for the leg_homing/activate/deactivate drivers — their
    # bus/fault gate + *_active() ODR needs differ from the fault/interp TUs.
    "coldstart_hal":     NATIVE_DIR / "coldstart_hal.cpp",
    # FW 53 (I-FW-19): the Stow gate, LINKED (not #included) so the cold-start ladder drivers can link
    # the same object once their call sites migrate (U2..U5). It calls homing_axis_in_flight(), which
    # each driver that links it must supply unless it #includes leg_homing.cpp (test_leg_homing);
    # fake_hal.o supplies a controllable one (fake_set_homing_axis) for test_fault_machine.
    "leg_stow_gate":     FIRMWARE_DIR / "leg_stow_gate.cpp",
    # A-N1: leg_interp.cpp's `hand7 reset` now calls fault_machine.h's
    # fault_hand_dev_prev_reset() so a reset re-baselines fault_machine.cpp's
    # own exceed-tick baseline too. test_leg_interp #includes leg_interp.cpp
    # but not fault_machine.cpp, so it needs SOME definition of that symbol —
    # this no-op stub. NEVER link it into test_fault_machine: that driver
    # #includes the REAL fault_machine.cpp, which defines the symbol itself,
    # and linking both would be a duplicate-definition error.
    "fault_hand_dev_stub": NATIVE_DIR / "fault_hand_dev_stub.cpp",
    # FW 57 U3: leg_freeze_tx (leg_stow_gate.o) is a lane stop. A driver that links the
    # Stow gate WITHOUT #including leg_interp.cpp links this recording stub; one that
    # #includes leg_interp.cpp (test_fault_machine, stall_chain, test_leg_activate)
    # has the real lane and must not link it (duplicate definition).
    "lane_stub":         NATIVE_DIR / "lane_stub.cpp",
}

# Test binaries: (driver source, objects to link). Each driver #includes the .cpp
# it tests (fault_machine.cpp/leg_interp.cpp), so those are NOT in the link list.
_BINARIES = {
    # FW 53 U4: the deferred stow's CONFIRM IDLEs / holds through the Stow gate.
    "test_fault_machine": (
        NATIVE_DIR / "test_fault_machine.cpp",
        ["axis_state", "ball_butler_state", "fake_hal", "leg_stow_gate"],
    ),
    # Stall-chain replay driver (stdin-driven, not doctest): the REAL leg_interp.cpp and fault_machine.cpp on one
    # fake clock, so a Hand delivery stall can be replayed STOP -> refusal -> guard exceed -> E-STOP latch.
    # Same TU/link arrangement as test_fault_machine. Used by tests/firmware/test_stall_stop_guard_chain.py.
    "stall_chain": (
        NATIVE_DIR / "stall_chain.cpp",
        ["axis_state", "ball_butler_state", "fake_hal", "leg_stow_gate"],
    ),
    "test_leg_interp": (
        NATIVE_DIR / "test_leg_interp.cpp",
        # FW 57 U5: leg_interp.cpp counts suppressed-stream ticks through leg_stow_gate's
        # ladder registry (leg_stow_gate.o supplies it; lane_stop comes from the #included leg_interp.cpp; the driver stubs
        # fault_can_bus_down for the gate's descent monitor).
        ["axis_state", "ball_butler_state", "fake_hal", "fault_hand_dev_stub", "leg_stow_gate"],
    ),
    # Platform-Teensy relay seam. #includes platform_relay.cpp; the
    # fake HAL supplies can_jugglebot_send + jugglebot_commands_allowed, and
    # is_platform_reply_id / hand_axis6_permitted are header-inline / generated.
    "test_platform_relay": (
        NATIVE_DIR / "test_platform_relay.cpp",
        ["axis_state", "ball_butler_state", "fake_hal"],
    ),
    # Get_Version sweep + raw-version cache. #includes version_check.cpp;
    # the fake HAL supplies can_jugglebot_send + jugglebot_commands_allowed + the
    # inbound-CAN3 injection hook, axes[] comes from axis_state.o.
    "test_version_check": (
        NATIVE_DIR / "test_version_check.cpp",
        ["axis_state", "ball_butler_state", "fake_hal"],
    ),
    # Hand ball-sensor poller. #includes gpio_poll.cpp AND version_check.cpp (the
    # Get_Version cache its gate reads — the two share no symbol names, so one TU
    # is ODR-clean); the fake HAL supplies can_jugglebot_send +
    # jugglebot_commands_allowed + the clock + time_synced, and the Serial stub
    # (hal_shims/Arduino.h) swallows the console/park lines.
    "test_gpio_poll": (
        NATIVE_DIR / "test_gpio_poll.cpp",
        ["axis_state", "ball_butler_state", "fake_hal", "leg_stow_gate", "lane_stub"],
    ),
    # The Platform Teensy's Hand fan decision: a pure header, so nothing to link.
    # The driver includes it by relative path, not through INCLUDES, because that
    # directory's generated headers share their names with the can-bridge's.
    "test_platform_hand_fan": (
        NATIVE_DIR / "test_platform_hand_fan.cpp",
        [],
    ),
    # The Platform Teensy's loop() decisions (FW 11): the tilt service, the inclinometer
    # re-probe scheduler and the CAN dispatch bound. Pure header (loop_service.h, which
    # includes the Platform's protocol_config.h); same relative-include rule as the fan.
    "test_platform_loop_service": (
        NATIVE_DIR / "test_platform_loop_service.cpp",
        [],
    ),
    # The Platform Teensy's IMU capture ring + protocol/state-machine logic: pure headers
    # (imu_capture.h, imu_proto.h), nothing to link. Same relative-include rule as the fan.
    "test_platform_imu": (
        NATIVE_DIR / "test_platform_imu.cpp",
        [],
    ),
    # The Platform IMU's loop() glue (FW 11, P2b): one bounded step per pass, back-off, the
    # TX-mailbox rule, anchors, FwUpdate halt. Pure header (imu_service.h), nothing to link.
    "test_platform_imu_service": (
        NATIVE_DIR / "test_platform_imu_service.cpp",
        [],
    ),
    # The same glue compiled as the DIAGNOSTIC build (-DPLATFORM_IMU_DIAG=1, defined in the driver): the
    # repurposed STATUS pages against the sketch's decode table. Pure header, nothing to link.
    "test_platform_imu_diag": (
        NATIVE_DIR / "test_platform_imu_diag.cpp",
        [],
    ),
    # Platform FW 14: the chunk-CRC table (lazy, exact per chunk) and the TX diag counters (mailbox
    # tracker, ECR deltas, the diag READ snapshot). Pure headers, nothing to link.
    "test_platform_imu_fw14": (
        NATIVE_DIR / "test_platform_imu_fw14.cpp",
        [],
    ),
    # Platform FW 15 (BUG-132): the 0x7DD slave stamped at reception (the ISR stamp ring) and its
    # envelope estimator, plus the receive-path health export. Pure headers, nothing to link.
    "test_platform_sync_rx": (
        NATIVE_DIR / "test_platform_sync_rx.cpp",
        [],
    ),
    # The ICM-42688 non-blocking init against the scripted Wire fake: register sequence, waits,
    # one transaction per call, absent chip, error recovery.
    "test_icm42688": (
        NATIVE_DIR / "test_icm42688.cpp",
        ["icm42688"],
    ),
    # Cold-start move ladders. Each driver #includes ONE real
    # module .cpp (defining its own *_active) + supplies the two sibling predicates
    # inline, and links coldstart_hal (NOT fake_hal — that would ODR-clash on the
    # module's own *_active and lacks the can_buses_stats/fault gate these use).
    # FW 53 U3: the abort paths go through the Stow gate and its shared descent monitor.
    # FW 57 U3: the driver also #includes leg_interp.cpp, the REAL Leg lane and choke the
    # ladder now moves the Legs with (time-base stubs inline in the driver).
    "test_leg_activate": (
        NATIVE_DIR / "test_leg_activate.cpp",
        ["axis_state", "ball_butler_state", "coldstart_hal", "leg_stow_gate", "fault_hand_dev_stub"],
    ),
    # FW 53 U2: the ladder's leg state changes go through the Stow gate (I-FW-19).
    "test_leg_deactivate": (
        NATIVE_DIR / "test_leg_deactivate.cpp",
        ["axis_state", "ball_butler_state", "coldstart_hal", "leg_stow_gate", "fault_hand_dev_stub"],
    ),
    # FW 53 U4: the A6 twin + Homing's frames through the gate (HOMING_OWNER).
    "test_leg_homing": (
        NATIVE_DIR / "test_leg_homing.cpp",
        ["axis_state", "ball_butler_state", "coldstart_hal", "leg_stow_gate", "lane_stub"],
    ),
    # FW 53 (I-FW-19): the Stow predicate, the de-energise wrappers, the hold and the HELD census,
    # against the cold-start fake (recording CAN3 TX, controllable clock, cs_stage_leg).
    "test_leg_stow_gate": (
        NATIVE_DIR / "test_leg_stow_gate.cpp",
        ["axis_state", "ball_butler_state", "coldstart_hal", "leg_stow_gate", "lane_stub"],
    ),
    # UDP-framing coverage: EXECUTE the hand-written C++ UDP framing (the network
    # trust boundary). Pure header (udp_protocol.h) — no linked objects.
    "test_udp_framing": (
        NATIVE_DIR / "test_udp_framing.cpp",
        [],
    ),
    # NetLock-coverage hardening: EXECUTE udp_link.cpp's NetLock coverage + RX drain budget. The
    # fake QNEthernet + recursive-mutex shims (hal_shims/QNEthernet.h,
    # arduino_freertos.h, net_lock_probe.h) let it assert that Ethernet.loop() and
    # every socket call run under NetLock, and that drain_socket is bounded by
    # UDP_RX_DRAIN_BUDGET. #includes udp_link.cpp (reaches its file-statics); the two
    # non-inline externals (micros64/net_ethernet_service) are stubbed in the driver,
    # so no linked objects.
    "test_udp_link": (
        NATIVE_DIR / "test_udp_link.cpp",
        [],
    ),
    # RPC-dispatch coverage: EXECUTE rpc.cpp dispatch()/send_axis_frame() — the
    # (method,axis) enforcement point + gate-basis routing. #includes rpc.cpp and
    # links the standard triple; the leg/hand/relay/version handlers are stubbed
    # inline in the driver (routing isolation), so no leg_*/relay/version .cpp link.
    "test_rpc_dispatch": (
        NATIVE_DIR / "test_rpc_dispatch.cpp",
        ["axis_state", "ball_butler_state", "fake_hal", "leg_stow_gate", "lane_stub"],
    ),
    # TX tri-state coverage: EXECUTE can_buses.h's header-inline classify_tx_write()
    # + the tx_reached_the_wire / tx_was_deferred predicates and the TxCls census
    # vocabulary. can_buses.cpp compiles in NO native binary, which is why the
    # write()-return rule was moved into the header in the first place — a contract
    # that cannot be executed cannot be defended. Pure header, no linked objects.
    "test_can_tx_result": (
        NATIVE_DIR / "test_can_tx_result.cpp",
        [],
    ),
    # FW 57 U9: the `cantest` self-test's pure logic (interlock, parser, verdict, restore-on-every-exit
    # runner against a fake port). Pure header, no linked objects.
    "test_can_selftest": (
        NATIVE_DIR / "test_can_selftest.cpp",
        [],
    ),
    # ODrive-encoder coverage: EXECUTE the real odrive_protocol.h encoders + emit a
    # cross-language golden (pinned by the Python xref to odrive.py). Pure header.
    "test_odrive_protocol": (
        NATIVE_DIR / "test_odrive_protocol.cpp",
        [],
    ),
    # Ball-butler-encoder coverage: EXECUTE the real ball_butler_protocol.h encoders + emit a
    # cross-language golden (pinned by the Python xref to ball_butler.py). Pure header
    # (the driver defines its own fixed clock for the deterministic throw_time).
    "test_ball_butler_protocol": (
        NATIVE_DIR / "test_ball_butler_protocol.cpp",
        [],
    ),
}


def have_gpp() -> bool:
    return shutil.which("g++") is not None


def _gpp_version() -> str:
    try:
        return subprocess.check_output(["g++", "--version"], text=True).splitlines()[0]
    except Exception:
        return "unknown"


def _source_hash() -> str:
    """Stamp over every input that can change a binary: all native harness files
    (shims, fake_hal, drivers, doctest.h), all firmware .cpp/.h, the flags, and
    the compiler version. Any change → cache miss → rebuild."""
    h = hashlib.sha256()
    h.update(" ".join(FLAGS).encode())
    h.update(_gpp_version().encode())
    h.update(Path(__file__).read_bytes())   # this file defines INCLUDES/_OBJECTS/_BINARIES
    files = []
    for d in (NATIVE_DIR, SHIM_DIR):
        files += sorted(p for p in d.glob("*") if p.is_file() and p.suffix in (".h", ".cpp"))
    files += sorted(p for p in FIRMWARE_DIR.glob("*") if p.suffix in (".h", ".cpp", ".ino"))
    files.append(PLATFORM_HAND_FAN)
    files.append(PLATFORM_LOOP_SERVICE)
    files += PLATFORM_IMU_HEADERS
    for p in sorted(set(files)):
        h.update(p.name.encode())
        h.update(p.read_bytes())
    return h.hexdigest()


def _run(cmd: list) -> None:
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(
            "native build command failed:\n  "
            + " ".join(str(c) for c in cmd)
            + f"\n--- stdout ---\n{res.stdout}\n--- stderr ---\n{res.stderr}")


def build_all(force: bool = False) -> dict:
    """Build both test binaries (hash-cached). Returns {name: Path}. Raises if g++
    is missing (callers should check have_gpp() first to skip gracefully)."""
    if not have_gpp():
        raise RuntimeError("g++ not found — native firmware harness needs a host C++ compiler")
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    key = _source_hash()
    stamp = CACHE_DIR / "build.stamp"
    bins = {name: CACHE_DIR / name for name in _BINARIES}

    def fresh() -> bool:
        return (not force and stamp.exists() and stamp.read_text() == key
                and all(b.exists() for b in bins.values()))

    if fresh():
        return bins

    # Cache miss. Several pytest files (and xdist workers) call build_all(); without a lock one worker can run
    # a binary another is relinking. Serialise the build with an exclusive flock and re-check the stamp once
    # held: the worker that waited finds the finished build and returns it. The stamp is written last, so a
    # reader that sees the new stamp sees complete objects and binaries.
    with open(CACHE_DIR / ".build.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if fresh():
            return bins
        # Recompile all shared objects, relink all binaries.
        objs = {}
        for name, src in _OBJECTS.items():
            obj = CACHE_DIR / f"{name}.o"
            _run(["g++", *FLAGS, *INCLUDES, "-c", str(src), "-o", str(obj)])
            objs[name] = obj
        for name, (driver, link_objs) in _BINARIES.items():
            _run(["g++", *FLAGS, *INCLUDES, str(driver),
                  *[str(objs[o]) for o in link_objs], "-o", str(bins[name])])
        stamp.write_text(key)
    return bins


def main(argv) -> int:
    if not have_gpp():
        print("g++ not found — cannot build the native firmware harness", file=sys.stderr)
        return 2
    bins = build_all(force="--force" in argv)
    print("Built native firmware test binaries:")
    for name, path in bins.items():
        print(f"  {name}: {path}")
    if "--golden" in argv:
        out = argv[argv.index("--golden") + 1]
        _run([str(bins["test_fault_machine"]), "--emit-golden", out])
        print(f"Emitted fault goldens → {out}")
    if "--odrive-golden" in argv:
        out = argv[argv.index("--odrive-golden") + 1]
        _run([str(bins["test_odrive_protocol"]), "--emit-golden", out])
        print(f"Emitted odrive goldens → {out}")
    if "--bb-golden" in argv:
        out = argv[argv.index("--bb-golden") + 1]
        _run([str(bins["test_ball_butler_protocol"]), "--emit-golden", out])
        print(f"Emitted BB goldens → {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
