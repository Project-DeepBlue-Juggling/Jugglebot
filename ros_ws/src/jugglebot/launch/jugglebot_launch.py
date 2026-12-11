from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
import glob
import os
import subprocess
import sys
from datetime import datetime


# ── Config freshness observability (plans/parked/refactor-2026-07.md Phase 5) ──
#
# Production is deliberately BUILD-FROZEN: every node imports the *installed*
# generated modules, so a YAML edit changes nothing until generate_config +
# colcon build have both run. Staler-than-expected fails safe; fresher-than-
# expected on an actuator path is the dangerous direction. The failure mode this
# leaves is not danger but CONFUSION — the operator edits a gain, relaunches,
# and the robot behaves exactly as before with no signal at all. So the fix is
# observability, not automatic freshness: name the staleness at bring-up.
#
# Two independent links in the chain, reported separately because the fixes
# differ:
#   A) YAML -> repo artifacts   (`generate_config.py --check`)  -> regenerate
#   B) repo artifacts -> INSTALLED copies (byte compare)        -> colcon build
#
# HARD CONTRACT: this NEVER blocks, delays past a bounded timeout, or fails the
# launch. Every failure path — checker missing, crash, timeout, unreadable
# install tree — degrades to one informational line. A bring-up must never be
# lost to its own diagnostics.
#
# The timeout is 30x the measured cost (0.33 s on the Jetson) and deliberately
# NOT generous: `ros2 launch` prints nothing at all until
# generate_launch_description() returns, so every second spent here is a frozen
# terminal with no explanation. 10 s is a hiccup; 30 s reads as a hang.
_DRIFT_CHECK_TIMEOUT_S = 10.0

# Only the Python artifacts are checked for install drift: they are the ones the
# ROS2 nodes import at runtime. The firmware headers are consumed by a compiler,
# not by this launch, and the codegen check (A) already covers them.
_INSTALLED_GENERATED_MODULES = ('hardware_config.py', 'protocol_config.py')

# Single severity per call site by construction (all LogInfo): Foxy's rcutils
# logger caches severity per source line and RAISES on a flip — that is what
# killed teensy_bridge_node on the first STANDBY arm (971d12c, 2026-07-31).
# Foxy's launch.actions offers LogInfo only, so "loud" is done with a banner,
# not with a severity.
_BANNER = '!' * 78


def _repo_root():
    """Locate the source repo this build came from.

    Order: explicit override -> walk up from THIS file -> the canonical path.

    The walk matters because the file executing here is the colcon-INSTALLED
    launch script under `<repo>/ros_ws/install/jugglebot/share/...`, so walking
    up until `config/generate_config.py` appears lands on the repo that produced
    this install. Parallel sessions on this project isolate with `git worktree`
    (memory: feedback_parallel_session_worktrees); with a hard-coded root, a
    launch built from a worktree would check the MAIN tree's YAML against the
    worktree's install and report drift that is purely an artifact of the
    diagnostic. Falling back to the canonical path keeps the old behaviour when
    the install tree lives outside the repo.
    """
    from jugglebot.repo_root import resolve_repo_root   # shared with teensy_bridge_launch.py
    return resolve_repo_root(__file__)


def _installed_jugglebot_dir():
    """Locate the colcon-installed `jugglebot` python package, or None.

    Walks AMENT_PREFIX_PATH rather than importing the package: importing would
    execute node modules (rclpy, numpy-quaternion, ...) inside the launch
    process for a diagnostic.
    """
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if not prefix:
            continue
        for cand in glob.glob(os.path.join(
                prefix, 'lib', 'python3.*', 'site-packages', 'jugglebot')):
            if os.path.isdir(cand):
                return cand
    return None


def _codegen_drift(repo):
    """Link A: source YAML vs the in-repo generated + delivered artifacts.

    Returns ``(drift_lines, note_lines)``; drift_lines empty == fresh. A check
    that could not RUN is a note, never drift — reporting "CONFIG DRIFT" for a
    missing checker would train the operator to ignore the banner.

    Shells out to `config/generate_config.py --check`, which renders every
    artifact in memory and diffs it — a guaranteed READ-ONLY operation
    (pinned by tests/firmware/test_config_drift.py). `sys.executable` here is
    the launch's interpreter, i.e. the SYSTEM python3.8, not the project venv;
    `--check` is deliberately dependency-light (stdlib + PyYAML) so it runs
    there.

    The checker's `SKIPPED:` / `NOT CHECKED:` lines are collected EVEN ON
    EXIT 0: they mean part of the surface was never compared, and a green line
    that silently covers half the artifacts is the exact trap this whole feature
    exists to close. `EXTERNAL DRIFT:` / `EXTERNAL SKIPPED:` are deliberately
    NOT collected — ../BallButler is a separate checkout whose firmware headers
    no node in this launch reads, and raising the banner for it would spend the
    banner's only asset, its credibility.
    """
    script = os.path.join(repo, 'config', 'generate_config.py')
    if not os.path.isfile(script):
        return [], ['codegen check skipped — %s not found' % script]
    proc = subprocess.run(
        [sys.executable, script, '--check'],
        cwd=repo, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        timeout=_DRIFT_CHECK_TIMEOUT_S)
    detail = proc.stderr.decode('utf-8', 'replace')
    stripped = [ln.strip() for ln in detail.splitlines()]
    notes = [ln for ln in stripped
             if ln.startswith('SKIPPED:') or ln.startswith('NOT CHECKED:')]
    if proc.returncode == 0:
        return [], notes
    lines = [ln for ln in stripped if ln.startswith('DRIFT:')]
    if lines:
        return lines, notes
    # Non-zero without DRIFT lines == the checker itself failed (bad YAML, bad
    # argument). Report it, but do not claim to know the config is stale.
    return [], notes + ['codegen check inconclusive — --check exited %d: %s'
                        % (proc.returncode, detail.strip().replace('\n', ' | '))]


def _install_drift(repo):
    """Link B: in-repo generated artifacts vs the colcon-INSTALLED copies.

    This is the one the codegen check cannot see, and it is the actual trap:
    `generate_config.py` was run, the repo is self-consistent, and the launch
    still runs last week's numbers because `colcon build` was not.

    A missing file on either side is a NOTE, never silence: an absent installed
    module is a packaging regression (setup.py stopped shipping it) and an
    absent source module means the wrong repo root was resolved — both would
    otherwise degrade into a green "installed copies agree".
    """
    installed = _installed_jugglebot_dir()
    if installed is None:
        return [], ['install check skipped — no jugglebot package on '
                    'AMENT_PREFIX_PATH']
    src_dir = os.path.join(repo, 'ros_ws', 'src', 'jugglebot', 'jugglebot')
    drift, notes = [], []
    for name in _INSTALLED_GENERATED_MODULES:
        src, dst = os.path.join(src_dir, name), os.path.join(installed, name)
        if not os.path.isfile(src):
            notes.append('install check skipped for %s — no repo copy at %s'
                         % (name, src))
            continue
        if not os.path.isfile(dst):
            notes.append('install check skipped for %s — not present in the '
                         'installed package (%s); colcon build?' % (name, dst))
            continue
        with open(src, 'rb') as f_src, open(dst, 'rb') as f_dst:
            if f_src.read() != f_dst.read():
                drift.append('STALE INSTALL: %s differs from the repo copy' % dst)
    return drift, notes


def _operator_console_actions():
    """Install the operator console on launch's screen handler; never raises.

    Local clock time instead of epoch nanoseconds, a short node name instead
    of the ``[skill_node-10]`` process prefix, WARN/ERROR tags + colour, and
    third-party chatter (rosbridge per-topic subscriptions, rosbag2's topic
    list, launch's "process started" lines) off the screen. SCREEN ONLY:
    launch.log, the per-process rcutils files and /rosout in the bag keep
    every raw line. jugglebot/launch_console.py has the contract (it never
    rewords jugglebot's own messages) and the escape hatch
    (``JUGGLEBOT_CONSOLE=raw``).

    Returns the actions to run: none when installed, one raw-output notice
    when not — presentation must never cost a bring-up."""
    try:
        from jugglebot.launch_console import install
        install()
        return []
    except Exception as exc:  # noqa: BLE001
        return [LogInfo(msg='[console] operator console unavailable (%s: %s) — '
                            'raw launch output.' % (type(exc).__name__, exc))]


# BUG-129 experiment: the Fast DDS profile that turns the shared-memory
# transport off for teensy_bridge_node only (UDPv4 only), used when
# bridge_shm:=false. Read from the source tree, like the bridge's PYTHONPATH.
_BRIDGE_UDP_PROFILE_REL = os.path.join(
    'ros_ws', 'src', 'jugglebot', 'resources', 'fastdds_bridge_udp_only.xml')


def _bridge_udp_profile():
    return os.path.join(_repo_root(), _BRIDGE_UDP_PROFILE_REL)


def _shm_actions(context):
    """OpaqueFunction body (BUG-129): clean stale Fast DDS shared-memory files
    and say which transport the bridge runs on. Runs before any node starts.
    Never raises: one INFO line per part, whatever happens."""
    lines = []
    try:
        if context.launch_configurations.get('shm_clean', 'true') == 'true':
            from jugglebot.dds_shm import clean_stale_shm, summary_line
            lines.append(summary_line(clean_stale_shm()))
        else:
            lines.append('shm clean off (shm_clean:=false)')
    except Exception as exc:  # noqa: BLE001 - a launch step must never fail the launch
        lines.append('shm clean unavailable (%s: %s), nothing removed'
                     % (type(exc).__name__, exc))
    try:
        if context.launch_configurations.get('bridge_shm', 'true') == 'true':
            lines.append('bridge shared memory on: teensy_bridge_node uses the '
                         'default Fast DDS transports (bridge_shm:=false turns it off)')
        elif os.path.isfile(_bridge_udp_profile()):
            lines.append('bridge shared memory off: teensy_bridge_node on Fast DDS '
                         'UDPv4 only (%s)' % _bridge_udp_profile())
        else:
            lines.append('bridge shared memory REQUESTED OFF but %s is missing: '
                         'Fast DDS logs an XML error and keeps its default '
                         'transports' % _bridge_udp_profile())
    except Exception as exc:  # noqa: BLE001
        lines.append('bridge shared memory state unknown (%s: %s)'
                     % (type(exc).__name__, exc))
    return [LogInfo(msg=line) for line in lines]


def _bag_summary_at_exit(context, bag_dir):
    """OpaqueFunction body: arm the end-of-session bag line. Never raises."""
    try:
        from jugglebot.launch_console import print_bag_summary_at_exit
        print_bag_summary_at_exit(bag_dir)
    except Exception:  # noqa: BLE001 — presentation must never cost a bring-up
        pass
    return []


def _config_freshness_actions():
    """Return the launch actions that report config freshness. Never raises."""
    try:
        repo = _repo_root()
        drift_a, notes_a = _codegen_drift(repo)
        drift_b, notes_b = _install_drift(repo)
        drift, notes = drift_a + drift_b, notes_a + notes_b
        if not drift and not notes:
            # Scope named precisely: the check covers what generate_config.py
            # renders. config/generated/udp_protocol.{h,py} come from a DIFFERENT
            # generator and are NOT covered — and a stale udp_protocol header is
            # a named past incident on this branch (24608bb), so "generated
            # artifacts agree" would be an over-claim exactly where it hurts.
            return [LogInfo(msg='[config] freshness check OK — hardware/protocol/'
                                'geometry codegen and the installed copies agree.')]
        if not drift:
            # Something could not be checked. Say so rather than reporting OK:
            # a green line for a check that never ran is worse than no line.
            return [LogInfo(msg='[config] freshness check PARTIAL — no drift in '
                                'what was checked; NOT checked: '
                                + '; '.join(notes))]
        msg = [_BANNER,
               '!!  CONFIG DRIFT WARNING — this launch is NOT running the '
               'source config.']
        msg += ['!!  ' + ln for ln in drift + notes]
        msg += ['!!',
                '!!  FIX:  python config/generate_config.py',
                '!!        cd ros_ws && colcon build --packages-select jugglebot',
                '!!        then RELAUNCH — the launch runs the INSTALLED copy.',
                '!!',
                '!!  Launch CONTINUES. Build-frozen config is the safe direction; '
                'this is a warning, never a gate.',
                _BANNER]
        return [LogInfo(msg='\n'.join(msg))]
    except Exception as exc:  # noqa: BLE001 — a diagnostic must never kill bring-up
        return [LogInfo(msg='[config] freshness check unavailable (%s: %s) — '
                            'continuing.' % (type(exc).__name__, exc))]


def generate_launch_description():
    # First, so every line after it — the freshness banner included — is
    # already on the operator console.
    console_actions = _operator_console_actions()

    # ── Launch arguments ─────────────────────────────────────────
    record = LaunchConfiguration('record')
    record_arg = DeclareLaunchArgument(
        'record',
        default_value='true',
    )

    # INERT since 2026-08-01.  This was PR 3a's per-launch override for
    # motor_guard's --friction-ff CLI tri-state; motor_guard no longer launches,
    # so nothing consumes it.  Kept DECLARED rather than deleted — same treatment
    # as enable_setpoint_output below — so `ros2 launch ... --show-args` still
    # names it and says it is inert.  Deleting the declaration would not make a
    # stale `friction_ff_enable:=true` an error either (Foxy silently ignores
    # unknown launch args), it would just make it invisible.  Friction FF itself
    # is unaffected: it lives in motor_guard, which is retained as a parked
    # fallback (the MPC chain it once served was removed 2026-09-01).
    friction_ff_enable_arg = DeclareLaunchArgument(
        'friction_ff_enable',
        default_value='yaml',
        description="DORMANT + INERT since the MPC dormancy (2026-08-01): its "
                    "only consumer was the motor_guard process, which this "
                    "launch no longer starts.",
    )

    # Throw aim-correction (the deployed 2D affine). This arg was documented
    # in the accuracy-testing flow but never wired through to the node — Foxy
    # silently ignores unknown launch args, so apply_aim_correction:=true was
    # a no-op and ball_butler_node started "(disabled)".
    apply_aim_correction = LaunchConfiguration('apply_aim_correction')
    # Default FALSE since 2026-11-30 (BUG-160): the 2026-10-09 table now ADDS
    # about 30 mm of shortfall (pooled median |dx| 23.9 mm with it, 10.5 mm
    # without); the online aim learner below replaces it on every Feed. The
    # table and its loader stay for the BallButler accuracy-calibration
    # workflow. Both on: ball_butler_node logs an ERROR and runs the learner
    # alone (never stacked).
    apply_aim_correction_arg = DeclareLaunchArgument(
        'apply_aim_correction',
        default_value='false',
        description='Load + apply the 2026-10-09 throw aim-correction affine '
                    'in ball_butler_node (resources/throw_affine_correction.json). '
                    'Default false (BUG-160): superseded by bb_aim_learner; kept for '
                    'the accuracy-calibration workflow. Never stacked with the learner.',
    )

    # Ball Butler's online aim learner (BUG-160, jugglebot/bb_aim_learner.py):
    # one capped offset per target, learned Feed by Feed from the Tracker's
    # Fit; the announced landing stays the uncorrected target. false = the
    # off switch (the command is then exactly the pre-learner one).
    bb_aim_learner = LaunchConfiguration('bb_aim_learner')
    bb_aim_learner_arg = DeclareLaunchArgument(
        'bb_aim_learner',
        default_value='true',
        description="Ball Butler's online aim learner (BUG-160): g 0.3, cap 40 mm, "
                    'state in temp/runtime/bb_aim/. false = off, the pre-learner command.',
    )

    # Pre-release platform hold (R4, 2026-09-29): seconds before every release
    # that the platform stops translating. Default 0 since 2026-10-31 (no hold);
    # 0.1 re-flies the hold for an A/B sitting.
    # The Hand's release shape (C-HAND-5, 2026-12-04): true = the stepped
    # release (the launch default 2026-11-02 to 2026-12-05), false = the
    # continuous release (flown through 2026-11-01, and the launch default
    # again since 2026-12-05 by owner decision after the FEAT-77 A/B). The
    # node's own parameter default and unified_cycle.RELEASE_ACC_STEP stay
    # true; this argument is what the robot flies. `ros2 param set
    # /trajectory_node release_acc_step true` switches it live between goals.
    release_acc_step = LaunchConfiguration('release_acc_step')
    release_acc_step_arg = DeclareLaunchArgument(
        'release_acc_step',
        default_value='false',   # NOT unified_cycle.RELEASE_ACC_STEP (true)
        description='trajectory_node: the Hand release shape. false = '
                    'continuous (default since 2026-12-05, FEAT-77); true = '
                    'stepped (the default 2026-11-02 to 2026-12-05).',
    )
    pre_release_hold_s = LaunchConfiguration('pre_release_hold_s')
    pre_release_hold_s_arg = DeclareLaunchArgument(
        'pre_release_hold_s',
        default_value='0.000',   # unified_cycle.PRE_RELEASE_HOLD_S
        description='trajectory_node: seconds before each release the platform '
                    'holds still (cup rides the launch line). 0.000 = default since '
                    '2026-10-31; set 0.1 to re-fly the hold.',
    )

    # can_node DELETED (SocketCAN decommission, 2026-07-06; see
    # logbook/2026-07-06-phase13-socketcan-decommission.md): its USB-CAN
    # path was dead in the three-bus topology — the bridge Teensy owns all CAN
    # buses, and teensy_bridge_node owns the UDP link. The source lives only in
    # git history (pre-deletion revision; see the parity matrix
    # ros_ws/docs/can-node-teensy-parity.md for the full capability mapping).

    # teensy_bridge_node — the can-bridge UDP link (owns the production leg/hand
    # topics + services, /bb/*, /cone/* incl. /bb/axis_estimates). Folded into
    # the main bring-up now that the cutover is complete. The bridge ALWAYS
    # starts DISARMED (mpc_active=0); arming is runtime-only via
    # /set_setpoint_output — automatic on ACTIVE entry (orchestrator auto-arm)
    # or manual with auto_arm:=false. See
    # ros_ws/src/jugglebot/jugglebot/ARMING_CONTRACT.md.
    teensy_ip = LaunchConfiguration('teensy_ip')
    teensy_ip_arg = DeclareLaunchArgument(
        'teensy_ip', default_value='192.168.42.2',
        description='Static IP of the can-bridge Teensy (ADR-0007).')
    enable_setpoint_output = LaunchConfiguration('enable_setpoint_output')
    enable_setpoint_output_arg = DeclareLaunchArgument(
        'enable_setpoint_output', default_value='false',
        description='DEPRECATED + INERT since the arming contract (2026-07-15): '
                    'boot-arming had zero preconditions and self-E-STOPd '
                    '(SETPOINT_STALE). The bridge logs an ERROR if true and stays '
                    'disarmed. Arming is runtime-only via /set_setpoint_output.')
    record_each_attempt = LaunchConfiguration('record_each_attempt')
    record_each_attempt_arg = DeclareLaunchArgument(
        'record_each_attempt', default_value='false',
        description='Record each Attempt on the Wave camera from launch (the GUI '
                    'checkbox / camera/auto_record_attempts toggles it at run time): '
                    'start at the Attempt\'s motion start, stop 2 s after its end. '
                    'wave_camera_can_adapter.md s8.1.')
    auto_arm = LaunchConfiguration('auto_arm')
    auto_arm_arg = DeclareLaunchArgument(
        'auto_arm', default_value='true',
        description='ARMING_CONTRACT A2: true (default) — the orchestrator arms '
                    'the setpoint wire on ACTIVE entry (after the bridge\'s '
                    'stream-then-arm pre-check passes) and FAULTs on persistent '
                    'refusal. false — the operator arms manually via '
                    '/set_setpoint_output (probe-first bench flow).')

    # TEMPORARY (BUG-57 diagnostic capture): full-rate Hand CSV capture. Default
    # ON while BUG-57's overshoot is being diagnosed (owner, 2026-11-02): flip
    # back to 'false' (or remove the whole TEMPORARY set) once BUG-57 closes.
    hand_capture = LaunchConfiguration('hand_capture')
    hand_capture_arg = DeclareLaunchArgument(
        'hand_capture', default_value='true',
        description='TEMPORARY (BUG-57): true -> teensy_bridge_node records every '
                    'received Hand sample to ~/Desktop/Jugglebot/temp/hand_capture/'
                    '*.csv (view with tools/probes/hand_capture_view.py).')

    # BUG-58: GC pause probe in both stream nodes. Default ON at launch since
    # 2026-11-04 (owner): it costs under 1 us/s per node, and the next
    # LANE_REFUSED has to be caught with it running. The node parameter itself
    # still defaults False, so tests and other launches install nothing.
    gc_probe = LaunchConfiguration('gc_probe')
    gc_probe_arg = DeclareLaunchArgument(
        'gc_probe', default_value='true',
        description='BUG-58: true (default) -> trajectory_node and teensy_bridge_node '
                    'log a 1 Hz GC_PROBE line (collections, max pause ms). '
                    'Diagnostic only; gc_probe:=false turns it off.')

    # BUG-129: stall watchdog in teensy_bridge_node. Default ON at launch: the
    # freeze it exists to catch happens at most once a launch, so it has to be
    # running when it does. Re-arm cost about 44 us at 20 Hz on its own thread,
    # nothing on the setpoint path (logbook 2026-11-23-bridge-stall-watchdog).
    # The node parameter defaults False, so tests and other launches arm nothing.
    stall_watchdog = LaunchConfiguration('stall_watchdog')
    stall_watchdog_arg = DeclareLaunchArgument(
        'stall_watchdog', default_value='true',
        description='BUG-129: true (default) -> teensy_bridge_node dumps every Python '
                    "thread's stack to temp/logs/stall_teensy_bridge_node_*.txt when it "
                    'stalls over 150 ms, and logs one WARN naming the file. '
                    'Diagnostic only; stall_watchdog:=false turns it off.')

    # 2026-11-29 stall instrumentation: the watchdog's timeout and the setpoint-loop
    # stall log threshold, as launch arguments (defaults = the node's own).
    # stall_watchdog_timeout_s:=0.03 catches 30-35 ms freezes (re-arm period is
    # derived from it); the setpoint thread's gaps over setpoint_stall_log_ms are
    # logged with their own end time.
    stall_watchdog_timeout_s = LaunchConfiguration('stall_watchdog_timeout_s')
    stall_watchdog_timeout_arg = DeclareLaunchArgument(
        'stall_watchdog_timeout_s', default_value='0.15',
        description='Stall watchdog timeout in seconds (default 0.15; 0.03 to catch '
                    '30-35 ms stalls). Only read when stall_watchdog is true.')
    # 2026-12-11: the same watchdog in trajectory_node, with the 40 Hz emitter loop as
    # its heartbeat, so the 20-45 ms emitter ticks behind the wake-gap WARNs get every
    # thread's stack named mid-stall. Default ON like the bridge's; 30 ms timeout
    # (re-arm period 5 ms, cost about 44 us at 20 Hz on its own thread, nothing on the
    # emit path). The node parameter itself defaults False.
    emitter_stall_watchdog = LaunchConfiguration('emitter_stall_watchdog')
    emitter_stall_watchdog_arg = DeclareLaunchArgument(
        'emitter_stall_watchdog', default_value='true',
        description='true (default) -> trajectory_node dumps every Python thread\'s stack '
                    'to temp/logs/stall_trajectory_node_*.txt when its emitter loop stalls '
                    'over emitter_stall_watchdog_timeout_s. Diagnostic only; '
                    'emitter_stall_watchdog:=false turns it off.')
    emitter_stall_watchdog_timeout_s = LaunchConfiguration('emitter_stall_watchdog_timeout_s')
    emitter_stall_watchdog_timeout_arg = DeclareLaunchArgument(
        'emitter_stall_watchdog_timeout_s', default_value='0.03',
        description='trajectory_node stall watchdog timeout in seconds (default 0.03). '
                    'Only read when emitter_stall_watchdog is true.')
    # 2026-12-11 (emitter-process.md Phase E0, owner decision 3): the emitter's catch-up
    # overrun rule. Off (default): an overrunning tick skips to the next grid instant
    # still ahead, so the overdue frame is never sent. On: the newest overdue grid
    # instant is sent at once, late, on its own stamp (never a not-yet-due one).
    # Twin check M4 passed 2026-12-11; unflown, so it stays off until a Sitting.
    emit_catch_up = LaunchConfiguration('emit_catch_up')
    emit_catch_up_arg = DeclareLaunchArgument(
        'emit_catch_up', default_value='false',
        description='true -> trajectory_node\'s emitter sends the newest overdue grid frame '
                    'at once after an overrunning tick (one late frame) instead of skipping '
                    'it (a missing frame). Default false (unflown).')
    setpoint_stall_log_ms = LaunchConfiguration('setpoint_stall_log_ms')
    setpoint_stall_log_arg = DeclareLaunchArgument(
        'setpoint_stall_log_ms', default_value='20.0',
        description='teensy_bridge_node logs one INFO line per setpoint-loop gap over '
                    'this many ms ("setpoint loop stall: gap ... ending at <epoch>").')

    # BUG-129 experiment, two separate switches; the stall watchdog counts
    # whether the freezes continue (logbook 2026-11-23-bridge-shm-clean-at-launch).
    # shm_clean, default ON: before any node starts, remove the Fast DDS
    # /dev/shm files no live process holds (jugglebot/dds_shm.py says how
    # "holds" is decided). No runtime change to any node.
    # bridge_shm, default ON (= today): bridge_shm:=false runs teensy_bridge_node
    # on a UDPv4-only Fast DDS profile, so every topic it publishes reaches its
    # readers over loopback UDP. Off by default because it changes the transport
    # of the Leg-path node; it is the decisive half of the experiment.
    shm_clean_arg = DeclareLaunchArgument(
        'shm_clean', default_value='true',
        description='BUG-129: true (default) -> before any node starts, remove the '
                    'Fast DDS files in /dev/shm that no live process locks, maps or '
                    'has open, and log one INFO line with the count. '
                    'shm_clean:=false turns it off.')
    bridge_shm = LaunchConfiguration('bridge_shm')
    bridge_shm_arg = DeclareLaunchArgument(
        'bridge_shm', default_value='true',
        description='BUG-129: true (default) -> teensy_bridge_node uses the default '
                    'Fast DDS transports (shared memory + UDP). false -> it runs on '
                    'UDPv4 only (resources/fastdds_bridge_udp_only.xml); every other '
                    'node keeps shared memory.')
    shm_actions = OpaqueFunction(function=_shm_actions)

    # BUG-58 cures for the 40 Hz stream stalls. gc_freeze is DEFAULT ON since
    # 2026-12-01 (owner; `gc_freeze:=false` turns it off); cpu_partition stays
    # opt-in (default off).
    gc_freeze = LaunchConfiguration('gc_freeze')
    gc_freeze_arg = DeclareLaunchArgument(
        'gc_freeze', default_value='true',
        description='BUG-58: true (default since 2026-12-01) -> trajectory_node '
                    'and teensy_bridge_node gc.collect()+gc.freeze() after init '
                    'and raise the gc thresholds (no gen2 pause over the 70 ms '
                    'firmware cover). gc_freeze:=false turns it off.')
    stream_forwarder = LaunchConfiguration('stream_forwarder')
    stream_forwarder_arg = DeclareLaunchArgument(
        'stream_forwarder', default_value='true',
        description='I-STREAM-3 (U6b): true (default since 2026-12-06, owner, after the '
                    'stall work flew and passed) -> teensy_bridge_node forwards the 40 Hz '
                    ':5557 Knot stream from the teensy_link.stream_forwarder PROCESS '
                    '(no rclpy, no shared GIL) and holds a stopped lane group after a '
                    'firmware STOP. stream_forwarder:=false = the in-process setpoint '
                    'thread, unchanged. '
                    'It never falls back silently: a forwarder that cannot start '
                    'stops the node.')
    bridge_gil_switch_interval_ms = LaunchConfiguration('bridge_gil_switch_interval_ms')
    bridge_gil_switch_interval_ms_arg = DeclareLaunchArgument(
        'bridge_gil_switch_interval_ms', default_value='0',
        description='FEAT-72 arm C (BUG-58): >0 -> teensy_bridge_node calls '
                    'sys.setswitchinterval(ms/1000) once before its executor spins, '
                    'so its setpoint thread waits at most about that long per GIL '
                    'hand-off (Python default 5 ms). Accepted 0.5..5; anything else '
                    'logs an ERROR and keeps the default. 0 (default) = off, unchanged.')
    bridge_merge_timers = LaunchConfiguration('bridge_merge_timers')
    bridge_merge_timers_arg = DeclareLaunchArgument(
        'bridge_merge_timers', default_value='true',
        description='FEAT-72 arm D (BUG-58): true -> teensy_bridge_node merges its '
                    'static default-group timers per period into one executor timer '
                    'each (100 / 10 / 1 Hz), callbacks in their unmerged order, so a 10 Hz '
                    'or 1 Hz instant wakes the executor once instead of several times. '
                    'One INFO line names the merge. true is the default since 2026-12-02 '
                    '(owner; Sitting 2026-12-02 arm D against arm A). '
                    'bridge_merge_timers:=false = one timer per callback.')
    stream_forwarder_fault_injection = LaunchConfiguration('stream_forwarder_fault_injection')
    stream_forwarder_fault_injection_arg = DeclareLaunchArgument(
        'stream_forwarder_fault_injection', default_value='',
        description='BENCH ONLY (FW 56 (the stall work, formerly called FW 54) stall validation). Empty (default) = off. The single '
                    'accepted value bench-only-i-understand needs stream_forwarder:=true, '
                    'spawns the forwarder with --allow-fault-injection and creates the '
                    '/fwd_fault_delay service (still refused unless the firmware reports '
                    'RIG_BENCH). Any other value stops the node at startup.')
    bench_stream_probe = LaunchConfiguration('bench_stream_probe')
    bench_stream_probe_arg = DeclareLaunchArgument(
        'bench_stream_probe', default_value='false',
        description='BENCH ONLY. true -> trajectory_node and skill_node are NOT started, '
                    'so a bench probe (tools/probes/fw54_bench_stall.py) can bind the :5557 '
                    'Setpoint funnel that trajectory_node otherwise owns. Nothing plans or '
                    'streams on the host in this mode: never use it on the robot.')
    cpu_partition = LaunchConfiguration('cpu_partition')
    cpu_partition_arg = DeclareLaunchArgument(
        'cpu_partition', default_value='false',
        description='BUG-58: true -> trajectory_node and teensy_bridge_node '
                    'pin to cpus 0-3, the CATCH-solve worker to cpus 4-5.')

    # ── Core ROS2 nodes ──────────────────────────────────────────
    orchestrator_node = Node(
        package='jugglebot',
        executable='orchestrator_node',
        parameters=[{
            'auto_arm_setpoint_output': auto_arm,
        }],
    )

    # motion_bridge_node was DELETED 2026-09-01 with the rest of the MPC chain
    # (dormant since 2026-08-01; the unified 7-DoF planner is the replanner the
    # parking preserved the option for, so the revival path is retired). It was
    # the MPC leg path's ROS side: motor_guard's :5556 interpolated stream ->
    # leg_lengths_topic -> can_node. can_node was deleted in the 2026-07-06
    # SocketCAN decommission and the bridge does not subscribe to
    # leg_lengths_topic, so the topic had no consumer even before that
    # (ros_ws/docs/can-node-teensy-parity.md:410, :548). Source, setup.py entry
    # point and tests are at git tag `mpc-final`; see
    # logbook/2026-09-01-mpc-chain-removed.md.
    #
    # ONE OPERATOR-VISIBLE CONSEQUENCE, deliberate and accepted: this node was
    # also the sole publisher of `motion/diagnostics` and `motion/tracking_error`.
    # The GUI subscribes to the former (gui/js/main.js:299), and its 3 s timeout
    # (gui/js/panels.js:697) now fires permanently, so the Motion panel badge sits
    # at DISABLED with a blank trajectory label (panels.js:758). That is honest —
    # the MPC motion chain IS disabled — and it degrades to a badge, never to a
    # false ERR. The two topics stay in the rosbag record list below and record
    # empty, for the same reason leg_lengths_topic does. The 2026-07-11 GUI work
    # (logbook/2026-07-11-gui-leg-setpoint-echo-poscmd.md) moved the *leg* half
    # off this node and explicitly flagged `motion/diagnostics` as the one
    # remaining GUI dependency; this is that dependency going dark. A GUI-side
    # rewording of the panel for the MVP topology is owed and out of scope here.

    mocap_node = Node(
        package='jugglebot',
        executable='mocap_node',
    )

    # ── Scheduling priority: the box is oversubscribed, so the fair-share ──
    #
    # MEASURED 2026-10-28 (BUG-21, logbook/2026-10-28-jb76-solve-tail-is-
    # environment-starvation-instrumented.md): with this launch up the Jetson's
    # six cores run at 4.3 cores busy idle and 5.5 cores busy while juggling,
    # ~13 tasks runnable at any instant. The planner's solver worker then gets
    # about 45 % of a core: every CATCH solve did ~65 ms of CPU and took 150 ms
    # (p50) / 225 ms (p90) of wall time, 59 involuntary context switches each,
    # and the 150 ms re-aim cliff refused most re-aims. Nothing outside the
    # launch mattered (two Claude CLIs 3 %, the box <8 % busy before launch).
    #
    # The scheduler cannot be told the worker matters more (rtprio and nice
    # limits are 0 for this user) but CAN be told these processes matter less:
    # `nice -n 10` weighs ~1/9 of nice 0 under CFS, so under contention they
    # yield to the time-critical chain (mocap -> tracker -> skill -> trajectory
    # + worker -> teensy_bridge, and orchestrator_node, which dispatches the
    # skills and handles the ENDs). They still get every idle cycle; only who
    # waits changes. Costs: the GUI stutters during a solve burst and the bag
    # may drop messages under contention. No root needed: raising niceness is
    # always allowed.
    #
    # The solver worker CAN run SCHED_FIFO 10 (trajectory_node parameter
    # `solver_rt_priority`; FEAT-31), pinned to CPUs 1-5 and fail-open to CFS,
    # but it is OFF (0) by default since 2026-10-28: it stalled the setpoint
    # stream >70 ms and tripped the firmware STOP. Re-enable only with a CPU
    # partition (see logbook/2026-10-28-jb95-solver-worker-sched-fifo.md).
    _low_priority = 'nice -n 10'

    spacemouse_handler = Node(
        package='jugglebot',
        executable='spacemouse_handler',
        prefix=_low_priority,
    )

    # ── The BLAS thread cap for the three nodes that CALL THE PLANNER ──────
    #
    # MEASURED 2026-09-06 (60+ reps, dose-response) — canonical record:
    # logbook/2026-09-06-uh3-first-attempt-refusals-and-estop.md § Diagnosis,
    # "Cause pinned (2026-09-06 evening)".
    #
    # A unified `plan_cycle` is thousands of SMALL numpy calls. Each fans out to
    # OpenBLAS's DEFAULT pool — six workers, one per core on this Jetson — and
    # those workers BUSY-SPIN between calls. On an idle box that costs nothing
    # (default 194-223 ms vs 195-207 ms capped: identical). Under load it is a
    # cliff, because the spinners are descheduled, every call pays a scheduler
    # round trip, and the spinners EVICT trajectory_node's own 40 Hz emitter
    # thread — the thread feeding the can-bridge's 250 ms setpoint watchdog:
    #
    #   busy cores │ default pool           │ *_NUM_THREADS=1
    #   ───────────┼────────────────────────┼─────────────────
    #       0      │  194- 223 ms           │ 195-207 ms
    #       1      │  520- 674 ms           │ 200-203 ms
    #       2      │  506- 546 ms           │ 207-210 ms
    #       3      │ 1350-2314 ms  ⚠ LATCH  │ 214-217 ms  (gap 27-31 ms)
    #
    # At three busy cores of six the emitter gaps 225-942 ms, SETPOINT_STALE latches
    # and the machine E-STOPs mid-rung. That is the band the UH-3 attempt's five
    # slow solves (1655.1 / 2021.2 / 2158.9 / 1461.5 / 1444.7 ms) sit in. Capped,
    # the solve is FLAT in box load.
    #
    # Also on ball_tracker_node since 2026-10-28 (BUG-21). The earlier reason for
    # leaving it out — "genuinely large-matrix work where a real thread pool
    # earns its keep" — did not match the code: the tracker's linear algebra is
    # 6x6 Kalman steps, an (n, 2) lstsq and 3-vector norms, and the live node
    # ran at 148 % of a core while juggling (36 % idle) because every one of
    # those small calls fanned out to the six-worker pool. Measured offline on
    # the 2026-10-28 14:29 bag (tools/probes/tracker_bag_replay.py, three
    # interleaved pairs): capped saves 40-45 % of the tracker's CPU, per-frame
    # latency is no slower at p50/p95/p99 and the worst single frame falls from
    # 11.5 to 3.3 ms, with byte-identical per-ball output. See
    # logbook/2026-10-28-jb76-solve-tail-is-environment-starvation-instrumented.md.
    #
    # NOT on mocap_node: untested there (its visible linalg is 3-vector and
    # quaternion norms, but it owns a calibration-solve worker thread whose
    # matrix sizes have not been surveyed). Left uncapped on purpose, and
    # tests/ros/test_launch_nodes.py keeps that boundary explicit.
    #
    # It must be set BEFORE numpy is imported, so a launch file is the only
    # place it can go. Each node reads it back at start-up and WARNs if it did
    # not land (jugglebot.motion.blas_threads.check_blas_threads) — grep the
    # launch terminal for `BLAS 1 thread`.
    _planner_blas_env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}

    ball_tracker_node = Node(
        package='jugglebot',
        executable='ball_tracker_node',
        # Capped 2026-10-28: see _planner_blas_env above (tracker paragraph).
        additional_env=dict(_planner_blas_env),
    )

    # Catch-timing correlation: matches each cone/catch_event against the nearest
    # predicted landing in throw_announcements and publishes cone/timing_result
    # (the per-catch predicted-vs-actual delta the GUI Catching Cone panel shows).
    # This node's ONLY launcher was catching_cone_test.launch.py, deleted in the
    # Phase 13 SocketCAN decommission (7c7f61b); its consumers stayed wired
    # (rosbag /cone/timing_result, the GUI panel), so cone/timing_result had zero
    # publishers and a piezo hit surfaced nothing even though teensy_bridge_node
    # keeps publishing cone/catch_event + cone/heartbeat. Restored here.  Matches
    # the deleted launch's declaration exactly (no params/remaps).
    catch_correlation_node = Node(
        package='jugglebot',
        executable='catch_correlation_node',
    )

    ball_butler_node = Node(
        package='jugglebot',
        executable='ball_butler_node',
        parameters=[{'apply_aim_correction': apply_aim_correction,
                     'aim_learner': bb_aim_learner}],
        prefix=_low_priority,   # see _low_priority above
    )

    # trajectory_node is the sole owner of the :5557 leg funnel. It replaced the
    # MPC hot path in the MVP cutover (a Jetson-side trajectory generator
    # streaming 40 Hz knots on the same seam); mpc_bridge_node and run_mpc.py
    # were deleted outright 2026-09-01, so there is no second binder left to
    # contend for :5557. Source at git tag `mpc-final`.
    trajectory_node = Node(
        package='jugglebot',
        executable='trajectory_node',
        condition=UnlessCondition(bench_stream_probe),  # BENCH ONLY: the probe owns :5557
        name='trajectory_node',
        # 'both', not 'screen': 'screen' kept this node's lines OUT of
        # ~/.ros/log/<run>/launch.log (it wrote only to the terminal), so the
        # run's launch.log could not answer anything about the planner.
        # 'both' = the screen (stdout too, as before) AND launch.log.
        output='both',
        # level_trim_deg: the residual level lean measured at R5 sitting 4
        # (31 self-tosses, tools/probes/level_vs_ballfit.py, wire convention,
        # logbook/2026-10-04-skill-stack-r5-sitting-4.md § 3). A launch
        # default since 2026-10-13: it was a per-sitting `ros2 param set`
        # runsheet row, and sitting 7's relaunch silently dropped it — the
        # P1 columns throws then landed +30 mm toward P2 (n=28) against +14
        # with it applied (sitting 7b, n=22). `ros2 param set` still
        # overrides it live; [0.0, 0.0] turns it off for an A/B.
        parameters=[{'pre_release_hold_s': pre_release_hold_s,
                     'release_acc_step': PythonExpression(
                         ["'", release_acc_step, "'.lower() == 'true'"]),
                     'level_trim_deg': [0.0945, 0.3678],
                     'gc_probe': PythonExpression(["'", gc_probe, "' == 'true'"]),
                     'gc_freeze': PythonExpression(["'", gc_freeze, "' == 'true'"]),
                     'cpu_partition': PythonExpression(
                         ["'", cpu_partition, "' == 'true'"]),
                     'stall_watchdog': PythonExpression(
                         ["'", emitter_stall_watchdog, "' == 'true'"]),
                     'stall_watchdog_timeout_s': PythonExpression(
                         ["float('", emitter_stall_watchdog_timeout_s, "')"]),
                     'emit_catch_up': PythonExpression(
                         ["'", emit_catch_up, "' == 'true'"])}],
        # THE node the cap exists for: it owns BOTH the planner (plan_cycle) and
        # the 40 Hz emitter thread the can-bridge's 250 ms SETPOINT_STALE watchdog
        # watches, so an uncapped BLAS pool here starves the wire from inside the
        # same process. See _planner_blas_env above and the 2026-09-06 UH-3 entry.
        additional_env=dict(_planner_blas_env),
    )

    # Skill-stack orchestrator shell (R2): schedule dispatch over
    # trajectory/install_segment (jugglebot/skill_node.py). It calls the
    # planner over the wire (trajectory_node does the solve), but it builds and
    # ticks the schedule itself — small, frequent numpy work on this node's own
    # thread, the same class of planner-adjacent work every other node on this
    # cap does — so it gets the same cap. See _planner_blas_env above and the
    # 2026-09-06 UH-3 entry.
    #
    # records_path (IDEA-3): the records ledger of the repo that produced THIS
    # install (`_repo_root`, the same walk teensy_bridge's PYTHONPATH uses
    # below). skill_node offers every juggling Attempt's end to it
    # (jugglebot/records.py). Since Phase C8 (plans/active/
    # night-shift-closeout.md) it writes the GITIGNORED runtime copy
    # `temp/runtime/records.md`, seeded from the tracked `docs/records.md`
    # (`records_tracked_path`) before its first write, so a running launch
    # never dirties the checkout and `jugglebot-pull` keeps pulling through a
    # Sitting; the debrief merges the copy back (tools/runtime_records.py).
    # The learner's Memory follows the same rule inside skill_node
    # (`runtime_paths.live_memory_path`). Both paths come from
    # `jugglebot/runtime_paths.py`, the one runtime path source. The node's
    # own default '' disables the ledger, so only a real launch writes it.
    from jugglebot import runtime_paths as _rtp
    skill_node = Node(
        package='jugglebot',
        executable='skill_node',
        condition=UnlessCondition(bench_stream_probe),  # BENCH ONLY: the probe owns :5557
        parameters=[{
            'records_path': _rtp.runtime_records_path(_repo_root()),
            'records_tracked_path': _rtp.tracked_records_path(_repo_root()),
        }],
        additional_env=dict(_planner_blas_env),
    )

    # teensy_bridge_node imports the top-level ``teensy_link`` package, which
    # lives at the REPO ROOT — OUTSIDE the ROS install tree — so prepend the
    # repo root to PYTHONPATH (mirrors teensy_bridge_launch.py, which carries
    # the full rationale for why teensy_link is deliberately NOT installed into
    # the ROS package: live-tree freshness for the hottest wire-format code,
    # instead of putting every protocol.py edit behind a `colcon build` whose
    # omission fails silently). Override host path via JUGGLEBOT_REPO.
    _jugglebot_repo = _repo_root()   # the tree that produced THIS install, never a fixed path (2026-09-11)
    _existing_pp = os.environ.get('PYTHONPATH', '')
    _bridge_pythonpath = (f"{_jugglebot_repo}:{_existing_pp}"
                          if _existing_pp else _jugglebot_repo)
    # BUG-129: bridge_shm:=false points FASTRTPS_DEFAULT_PROFILES_FILE at the
    # UDPv4-only profile in this node's environment only. The variable NAME is
    # the substitution: with bridge_shm true the same path goes to an inert
    # variable, because Fast DDS 2.1.4 logs an XMLPARSER Error for an empty
    # FASTRTPS_DEFAULT_PROFILES_FILE (probed 2026-11-23), so there is no
    # "blank" value that means unset.
    _bridge_env = {
        'PYTHONPATH': _bridge_pythonpath,
        PythonExpression([
            "'FASTRTPS_DEFAULT_PROFILES_FILE' if '", bridge_shm,
            "' == 'false' else 'JUGGLEBOT_BRIDGE_UDP_PROFILE_UNUSED'"]):
            _bridge_udp_profile(),
    }
    teensy_bridge_node = Node(
        package='jugglebot',
        executable='teensy_bridge_node',
        name='teensy_bridge_node',
        output='both',   # see trajectory_node: launch.log gets it too
        parameters=[{
            'teensy_ip': teensy_ip,
            'enable_setpoint_output': enable_setpoint_output,
            'camera_auto_record_attempts': record_each_attempt,
            # Hand torque-FF operating gain, ADOPTED 2026-09-16 after the R3
            # apex-ladder A/B (tests/hardware/session_skills_r3_apex_ladder.md):
            # K=0.7 closed the hand meas/cmd gap from 1.05-1.22x (K=0) to
            # 1.00-1.05x across every rung with peak current staying well
            # under the 48 A live cutoff (max 39.9 A). The node's own
            # declared default stays 0.0 (see teensy_bridge_node.py) as the
            # bare-launch fail-safe; this override is what a real launch runs.
            'hand_torque_ff_gain': 0.7,
            # TEMPORARY (BUG-57 diagnostic capture): '' = off.
            'gc_probe': PythonExpression(["'", gc_probe, "' == 'true'"]),
            'gc_freeze': PythonExpression(["'", gc_freeze, "' == 'true'"]),       # BUG-58
            'stream_forwarder': PythonExpression(["'", stream_forwarder, "' == 'true'"]),  # U6b
            'stream_forwarder_fault_injection': stream_forwarder_fault_injection,  # BENCH ONLY
            'stall_watchdog': PythonExpression(["'", stall_watchdog, "' == 'true'"]),  # BUG-129
            'stall_watchdog_timeout_s': PythonExpression(["float('", stall_watchdog_timeout_s, "')"]),
            'setpoint_stall_log_ms': PythonExpression(["float('", setpoint_stall_log_ms, "')"]),
            'cpu_partition': PythonExpression(["'", cpu_partition, "' == 'true'"]),
            'bridge_gil_switch_interval_ms': PythonExpression(
                ["float('", bridge_gil_switch_interval_ms, "')"]),   # FEAT-72 arm C
            'bridge_merge_timers': PythonExpression(
                ["'", bridge_merge_timers, "' == 'true'"]),   # FEAT-72 arm D
            'hand_capture_dir': PythonExpression([
                "'", os.path.expanduser('~/Desktop/Jugglebot/temp/hand_capture'),
                "' if '", hand_capture, "' == 'true' else ''"]),
        }],
        additional_env=_bridge_env,   # PYTHONPATH + the BUG-129 bridge_shm switch
        # BUG-26 (2026-11-01): the shutdown Stow is bounded at _SHUTDOWN_DEACTIVATE_TIMEOUT_S = 6 s plus a
        # ~0.2 s settle; launch's default 5 s SIGINT->SIGTERM would kill the node before it
        # can log the outcome (the descent itself is ODrive/firmware-owned and finishes
        # anyway). Pinned by tests/ros/test_bridge_launch_sigterm.py.
        sigterm_timeout='8',
    )

    # ── motor_guard: NOT LAUNCHED (since 2026-08-01) ─────────────
    # The 500 Hz interpolator + safety monitor sat between the MPC and the
    # motors on the OLD topology. In the MVP topology it drives nothing: the leg
    # path is trajectory_node -> :5557 -> teensy_bridge_node -> the can-bridge
    # Teensy, which does its own 500 Hz interpolation, and the guard's :5556
    # output "simply goes unconsumed" (teensy_bridge_node.py, the
    # _SetpointCommandSource docstring). The GUI migrated off it too
    # (ros_ws/gui/js/main.js:417).
    #
    # SAFETY AUTHORITY on the leg path is the Teensy-side MAX_DEVIATION guard,
    # not this process — it has been that way since the Teensy-side cutover;
    # launching motor_guard was not adding a safety layer, only a dead process.
    # The console_scripts entry point + the module + its per-commit safety tests
    # all stay, and motor_guard OUTLIVES the MPC: it is the validated Python twin
    # that the hermite_xref firmware trust chain drives
    # (tools/probes/teensy_link_profiling/hermite_xref/xref.py). Its former
    # feeder (motion_bridge_node) and consumer (HardwarePlant) were deleted
    # 2026-09-01, so re-adding this ExecuteProcess alone would start a process
    # with no input and no reader — it is a parked fallback, not a revival path.

    # ── Rosbridge (WebSocket bridge for the GUI) ─────────────────
    # Launched as direct Nodes rather than including the stock
    # rosbridge_websocket_launch.xml, because that launch file does not expose
    # the tornado websocket keepalive as an <arg>, so it always ran with
    # websocket_ping_interval=0 — server-side pings OFF. Without pings, a
    # half-open browser↔rosbridge socket (dead TCP/NAT path) is never detected
    # server-side, no 'close' event ever reaches the browser, and the GUI's
    # reconnect-on-close path can't fire — the GUI sits 'disconnected' until a
    # manual refresh (2026-07-11 forensics). Pinging every 10 s keeps idle
    # NAT/TCP state alive AND, on a genuinely dead path, closes the socket after
    # the 30 s timeout so the browser finally gets 'close' and self-heals.
    #
    # This reproduces the XML's non-ssl node (ssl defaults false there, so its
    # ssl variant never ran) plus the rosapi node it also launched — nothing is
    # dropped. All other XML params equal the node's own defaults; only
    # retry_startup_delay was a real override (2.0 → 5.0), preserved here.
    # output='log' captures rosbridge's client connect/disconnect lines in the
    # per-process launch log — they were absent before, which is why the
    # transport drop could not be confirmed from logs. On Foxy 'log' ALSO
    # prints stderr (where rcutils writes) to the screen; the operator console
    # (_operator_console_actions) cuts that down to one line per GUI
    # connect/disconnect plus rosbridge's errors, and launch.log keeps it all.
    #
    # executable is jugglebot's OWN rosbridge_websocket_lean, not the stock
    # rosbridge_server one, since 2026-09-14: the stock executable leaks a
    # service client on every call (rclpy never frees it — the GUI's topic
    # discovery calls /rosapi/topics every 3 s, so idle rosbridge CPU measured
    # 2.95% -> 59.45% after 1,200 such calls, an hour's worth) and drives its
    # executor from a 1 ms tornado timer (measured 34.7% -> 24.3% under load
    # moving to a dedicated spin thread). rosbridge_websocket_lean.py wraps the
    # stock 1.3.1 node with both fixes; see its module docstring and
    # logbook/2026-09-14-rosbridge-cpu-leak-and-spin.md for the full numbers.
    # All parameters below (including the ping settings and their rationale
    # above) are unchanged — the lean node reads them identically.
    rosbridge_websocket_node = Node(
        package='jugglebot',
        executable='rosbridge_websocket_lean',
        name='rosbridge_websocket',
        output='log',
        prefix=_low_priority,   # see _low_priority above
        parameters=[{
            'port': 9090,
            'retry_startup_delay': 5.0,
            'websocket_ping_interval': 10,
            'websocket_ping_timeout': 30,
        }],
    )
    rosapi_node = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        output='log',
    )

    # ── Rosbag recording (optional) ──────────────────────────────
    bags_dir = os.path.join(os.path.expanduser('~'), 'Desktop', 'rosbags')
    timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    bag_dir = os.path.join(bags_dir, timestamp)

    # Where this run's bag is (the runsheets say "note the bag folder it
    # prints"; rosbag2 itself never prints it): one line as recording starts,
    # and — the one to copy — the launch shell's very LAST line, printed after
    # every process has exited and rosbag2 has closed the bag, with its size
    # (launch_console.print_bag_summary_at_exit: an atexit hook, since launch
    # has no event later than its own shutdown). Or one line saying there is
    # no bag.
    rosbag_banner = LogInfo(msg='recording bag -> %s' % (bag_dir,),
                            condition=IfCondition(record))
    rosbag_exit_line = OpaqueFunction(function=_bag_summary_at_exit,
                                      args=[bag_dir],
                                      condition=IfCondition(record))
    no_bag_banner = LogInfo(msg='NOT recording a bag (record:=false)',
                            condition=UnlessCondition(record))

    rosbag_record = ExecuteProcess(
        name='rosbag_record',
        prefix=_low_priority,   # see _low_priority above
        cmd=[
            'ros2', 'bag', 'record',
            '/robot_state',
            '/leg_lengths_topic',
            # Accepted leg setpoints (u0, motor revs) echoed by teensy_bridge_node
            # from the :5557 funnel — the commanded side of the leg tracking
            # story for bag analysis. leg_lengths_topic stays in the record list
            # even though its only publisher (motion_bridge_node) has not run
            # since 2026-08-01 and was deleted 2026-09-01: recording a silent
            # topic costs nothing, and it keeps bag schemas comparable across the
            # dormancy boundary. Same applies to /motion/tracking_error and
            # /motion/diagnostics below — motion_bridge_node was their sole
            # publisher too, so all three now record empty permanently.
            '/leg_setpoint_echo',
            '/hand_telemetry',
            '/mocap_data',
            '/platform_pose_topic',
            '/rigid_body_poses',
            # The software robot frame (latched, publish-on-change + 5 s heartbeat) and
            # mocap/status (5 Hz: robot_frame_* keys incl. settled / move_count) — the
            # 2026-10-19 14:24 sitting's move timeline had to be REPLAYED from
            # /mocap_data because neither was recorded.
            '/robot_frame',
            '/plumb_line/gravity_world_xy',   # latched plumb-line gravity vector (FEAT-27)
            '/bb/aim_learner_status',         # latched Ball Butler aim learner state, republished per Feed (BUG-160)
            '/mocap/status',
            '/orchestrator_state',
            '/control_mode_topic',
            '/orchestrator_command',
            # The fault channel. Without it a latched guard E-STOP (SETPOINT_STALE /
            # MAX_DEVIATION) leaves NO trace in the bag — the 2026-07-09 S2 session's
            # E-STOP was only visible on the live topic, making the bag unable to
            # explain its own gap. Carries fault_state, mpc_active, setpoints_sent/
            # _rejected, link + bus health.
            '/link_status',
            '/trajectory/status',
            '/trajectory/diagnostics',
            '/trajectory/target_feedback',
            # /platform_target_reached removed (SocketCAN decommission): its only publisher
            # (can_node) is deleted; completion is reported via RPC returns
            # (disposition per the can_node<->Teensy parity audit, 2026-07-06).
            '/bb/heartbeat',
            '/bb/calibration_result',
            '/bb/calibration_attempt',   # every sweep's outcome (keep-last-good, 2026-10-10)
            '/qtm_clock_offset_sec',
            '/motion/tracking_error',
            '/motion/diagnostics',
            '/gravity_offset',
            '/leg_torques_diagnostic',
            '/balls',
            '/human_throws',   # PWAY-11 P1: Human Throw event (idle unless detect_human_throws)
            '/human_throw_truth',   # I-LEARN-3: each human Throw's true Catch-plane crossing
            '/throw_announcements',
            '/cone/catch_event',
            '/cone/heartbeat',
            '/cone/timing_result',
            # Wave camera adapter (ADR-0014): the record start/stop instants
            # are what lines recorded footage up with this bag, so they are
            # bagged; the heartbeat and diag give the sync/fault context.
            '/hand_fan/status',
            # Platform IMU capture upload progress / verdicts (IDEA-20 P3b): ~2 Hz,
            # a few hundred bytes; the capture itself goes to temp/imu_capture/, not the bag.
            '/platform_imu/status',
            '/camera/heartbeat',
            '/camera/record_event',
            '/camera/auto_record',
            '/camera_diag',
            '/bb/odrive_diag',
            '/bb/axis_estimates',
            # The two telemetry gaps the 2026-07-18 uptime-lag investigation
            # named (logbook/2026-07-18-teensy-uptime-tracking-degradation.md,
            # Addendum). /profile is the 1 Hz firmware instrumentation —
            # udp_rtt_us, udp_jitter_us, interp deadline misses/jitter — which
            # WAS published but never bagged, so that entry could only tell the
            # operator to "watch it live" and its seven-session table could
            # never be joined to RTT-vs-uptime after the fact. /leg_cmd_executed
            # is the Teensy's post-clamp executed leg command at 100 Hz, the
            # middle timeline between /leg_setpoint_echo (what the Jetson asked
            # for) and robot_state (what the encoders did); without it a
            # degraded session's bag cannot say whether the lag is transport,
            # interp, or ODrive. Together they are what makes a degraded bag
            # self-diagnosing instead of merely degraded.
            '/profile',
            '/leg_cmd_executed',
            # The third gap from the same Addendum, closed by FW 11's additive
            # CLOCK_DIAG (0x8F): one sample per accepted time-of-day anchor
            # carrying the bridge's wall-clock discipline state (pre-slew offset
            # error, exchange RTT, implied crystal ppb) AND the 500 Hz interp
            # ladder's recover-slew / Mode-2-extrapolation occupancy, neither of
            # which was uplinked at all. It is the raw material
            # plans/active/bridge-clock-frequency-discipline.md Phase 1 needs —
            # the actual crystal ppm and its thermal coefficient come from a fit
            # over HOURS of these samples, which is only possible if the whole
            # series is in the bag. ~1 msg / 30 s. NOTE: the can-bridge is
            # deliberately still on FW 10 until after the S1 aged-bridge
            # experiment (a flash is a reboot, and the aged state IS the
            # experiment), so until that flash this topic records EMPTY — which
            # is precisely the add-a-silent-topic case the rule below blesses.
            '/clock_diag',
            # The confirmation instrument for what S1 (2026-08-12) left open,
            # carried by FW 12's additive CACHE_DIAG (0x91): the can-bridge's own
            # per-axis ENCODER-CACHE AGE floor and peak per 1 s window, plus the
            # CAN RX-ring depth/cap-hit counters. S1 put the uptime latency drift
            # inside the Teensy with the transport, the interp deadline, the heap
            # and the ODrives all cleared, leaving one fork — a stale encoder
            # cache under the lead clamp, or a leg that genuinely trails — and
            # /robot_state and /leg_cmd_executed cannot separate them because
            # they read that same cache. This topic is the only place the answer
            # exists, and the answer is a TREND over an hours-long soak, so a
            # session that publishes it without recording it produces nothing.
            # 1 msg/s. Records EMPTY until the bridge is flashed to FW 12.
            '/cache_diag',
            # The CONVICTION INSTRUMENT for what S2 (2026-08-13) left as the
            # surviving candidate, carried by FW 13's additive RING_DIAG (0x92):
            # the CAN RX ring's TRUE occupancy (from head/tail, probed the
            # instant after the drain loop) beside the `_available` count the
            # rest of the firmware believes. Their difference is the FlexCAN_T4
            # leak — events() pops the ring before its NVIC_DISABLE_IRQ guard,
            # the ISR's increment races the task's decrement one-directionally,
            # and the drain stops early leaving frames stranded and every later
            # delivery that many frames old. /cache_diag's ring fields CANNOT
            # substitute: they come from getRXQueueCount(), i.e. from the very
            # count the race corrupts, so they read healthy through a leaked
            # ring. The verdict is a trend over an hours-long soak, so a session
            # that publishes this without recording it produces nothing.
            # 1 msg/s. Records EMPTY until the bridge is flashed to FW 13.
            '/ring_diag',
            # ── THE ONE LIST (toss-selftuning D18, 2026-08-10) ──────────────
            # Until now two divergent record lists existed — this one and the
            # operator runbook's — and NEITHER was sufficient: the runbook's had
            # /rosout and /catch/pretilt_hold but not /balls or /mocap_data (the
            # two the mocap landing offset and the tracker join need), and this
            # one had the reverse. Their UNION is what a session actually needs,
            # so this list became the union and the runbooks now say
            # `record:=true` instead of maintaining a second one.
            #
            # Root cause for adding rather than trimming: a missing topic is
            # unrecoverable after the fact, and a recorded silent topic costs
            # nothing — exactly the argument /leg_lengths_topic above already
            # makes. The 2026-08-10_16-30-44 sitting is the standing evidence:
            # it lacks every topic below, so its bag can never answer what the
            # catch latch, the reach centre or the commanded pose were doing.
            #
            # ALL low-rate, no exception — the busiest is
            # /trajectory/commanded_position, and that is a Point on
            # trajectory_node's create_timer(0.2, _publish_status), i.e. 5 Hz.
            # (The plan's § 3.5 called it 40 Hz and built a bag-size caveat on
            # it; corrected 2026-08-11. There is no bag-size objection here.)
            #
            # "Will rosbag2 record a topic that does not exist yet?" — YES on
            # this box, and that is measured rather than assumed. rosbag2 0.3.11
            # (Foxy) recorded /motion/diagnostics into
            # ~/Desktop/rosbags/2026-08-10_16-30-44 with its type resolved and
            # message_count 0, and motion_bridge_node — its SOLE publisher — had
            # not been launched since 2026-08-01 and is now deleted. The action topics below are a
            # strictly easier case: their publishers exist from node startup, so
            # the only exposure was a startup race, and that evidence closes it.
            '/rosout',
            '/toss/record',
            # The aim map's loaded/applied/version verdict (C-TOSS-CAL-1).
            # Latched and published only on load/reload, so a bag is the only
            # after-the-fact witness that a session's map was DORMANT rather
            # than applied — the distinction the whole provenance gate exists
            # for, and one no per-toss record can prove was not edited later.
            '/toss/calibration_status',
            # The BB firmware's TERMINAL throw outcome, relayed by
            # ball_butler_node (2026-08-11). bb/throw_at_target is
            # fire-and-forget, so this is the ONLY channel on which
            # THROW_ABORTED_NOT_SETTLED — BB not positioned in time, ball never
            # left — is observable at all. Its FSM-era consumer
            # (reload_coordinator_node's reload interlude retry logic) was
            # deleted at R4 (2026-09-24, census_fsm_deletion.md Cluster A);
            # kept in the bag regardless — a publisher-with-no-consumer today
            # is still the only channel this outcome reaches at all, for
            # whatever reads it next.
            '/bb/throw_outcome',
            '/trajectory/commanded_position',
            # The skill-stack start surface's action feedback + status (R4
            # owner decision D3): the per-attempt phase string and the goal
            # terminal (COMPLETED/STOPPED/<end_code>, throws/caught). Replaces
            # the FSM /jugglebot/toss(_continuous) action topics above —
            # jugglebot/juggle is now THE start surface every live session
            # dispatches through, and nothing else in a bag carries WHICH
            # attempt a given instant belongs to, which is the join a
            # per-throw corpus is built on.
            '/jugglebot/juggle/_action/feedback',
            '/jugglebot/juggle/_action/status',
            '-s', 'mcap', '-o', bag_dir,
        ],
        # 'log': everything into launch.log; on the screen the operator
        # console hides the per-topic "Subscribed to" list and keeps errors.
        output='log',
        condition=IfCondition(record),
    )

    # ── Assemble launch description ──────────────────────────────
    # The freshness banner goes FIRST so it is not buried under node startup
    # chatter (the whole point is that the operator sees it).
    return LaunchDescription([
        *console_actions,
        *_config_freshness_actions(),
        record_arg,
        friction_ff_enable_arg,
        apply_aim_correction_arg,
        bb_aim_learner_arg,
        pre_release_hold_s_arg,
        release_acc_step_arg,
        teensy_ip_arg,
        enable_setpoint_output_arg,
        record_each_attempt_arg,
        auto_arm_arg,
        gc_probe_arg,  # BUG-58 diagnostic
        stall_watchdog_arg,  # BUG-129 diagnostic
        stall_watchdog_timeout_arg,
        emitter_stall_watchdog_arg,   # trajectory_node emitter heartbeat
        emitter_stall_watchdog_timeout_arg,
        emit_catch_up_arg,            # trajectory_node emitter overrun rule
        setpoint_stall_log_arg,
        gc_freeze_arg,      # BUG-58 gc_freeze (default ON since 2026-12-01)
        stream_forwarder_arg,  # I-STREAM-3 / U6b (default ON since 2026-12-06)
        bridge_gil_switch_interval_ms_arg,  # FEAT-72 arm C (default 0 = off)
        bridge_merge_timers_arg,  # FEAT-72 arm D (default ON since 2026-12-02)
        stream_forwarder_fault_injection_arg,  # BENCH ONLY FW 56 stall hook (default off)
        bench_stream_probe_arg,  # BENCH ONLY: no trajectory_node / skill_node (default off)
        cpu_partition_arg,
        hand_capture_arg,  # TEMPORARY (BUG-57 diagnostic capture)
        shm_clean_arg,     # BUG-129 experiment
        bridge_shm_arg,
        # BUG-129: after the arguments, BEFORE the first node, so the clean
        # never races a participant this launch starts.
        shm_actions,
        # Infrastructure (gui_server.py runs independently in the background)
        rosbridge_websocket_node,
        rosapi_node,
        # Core nodes
        orchestrator_node,
        mocap_node,
        spacemouse_handler,
        ball_tracker_node,
        catch_correlation_node,
        ball_butler_node,
        trajectory_node,
        skill_node,
        teensy_bridge_node,
        # Recording (conditional)
        rosbag_banner,
        rosbag_exit_line,
        no_bag_banner,
        rosbag_record,
    ])
