/**
 * main.js — Entry point: init ROS, viewer, panels, wire callbacks.
 *
 * Wires together ros-bridge, the 3D viewer, status panels, and command controls.
 * Subscribes to all ROS topics and routes data to the appropriate modules.
 */

import * as clock from './clock.js';
import * as ros from './ros-bridge.js';
import { setRobotAxisStates } from './robot-meshes.js';
import { initViewer, sceneGroups, registerPickables, onMeshPick } from './viewer.js';
import {
    initStewartModel, updateStewartPose, setLegFault, setHandFault,
    getStewartPickables,
} from './stewart-model.js';
import { legLengthsToPose } from './stewart-fk.js';
import { initMocapMarkers, initRigidBodyTriads, updateMocapMarkers, updateRigidBodyAxes } from './mocap-markers.js';
import { initCatchingConeModel, updateCatchingCone } from './catching-cone-model.js';
import {
    initBallButlerModel, updateBallButler, setBallButlerCalibration,
    setBBPitchFault, setBBHandFault,
    getBallButlerPickables,
} from './ball-butler-model.js';
import {
    initAllPanels, initCollapsiblePanels, updateMotorGrid, updateOrchestratorState,
    updateFlags, updateBBPanel, setBBDisconnected, updateBBCalibration,
    updateBBCalibrationAttempt,
    updateTrackingError, updateMotionPanel,
    recordTopicMessage, registerTopic, updateTopicMonitor, clearTopicData,
    setReportedMocapRate, REPORTED_TOPICS,
    setMocapConnected, setMocapAligned,
    updateConeHeartbeat, updateConeTimingResult, setCatchingConeDisconnected,
    resetBBCalibration, updateBallHeld,
} from './panels.js';
import {
    initCanTrafficPanel, canTrafficOnProfile, canTrafficOnLinkStatus,
    setCanTrafficRosLink,
} from './can-traffic.js';
import {
    initUdpTrafficPanel, udpTrafficOnDiag, udpTrafficOnLinkStatus,
    udpTrafficOnClockDiag, setUdpTrafficRosLink,
} from './udp-traffic.js';
import {
    initHardwareVersionsPanel, hardwareVersionsOnLinkStatus,
    setHardwareVersionsRosLink,
} from './hardware-versions.js';
import { onRobotFrame, onMocapStatus } from './robot-frame.js';
import { initPlumbLine, plumbLineOnMocapStatus, plumbLineReset } from './plumb-line.js';
import { initCommands, updateCommandStates } from './commands.js';
import { initConsoleView, consoleOnLog, attachConsoleReplay } from './console-view.js';
import { getReplayMode } from './replay/wiring.js';
import { initReplayUi } from './replay/ui/index.js';
import { bbAimOnHeartbeat, bbAimOnOrchestratorState } from './bb-aim.js';
import {
    initStateMinimap, minimapOnOrchestratorState, minimapOnControlMode,
    minimapOnRobotState, minimapOnLinkStatus, minimapOnLegSetpointEcho,
    minimapOnSkillAttempt, minimapResetForSeek,
} from './state-minimap.js';
import {
    INITIAL_HEIGHT_MM, MM_TO_REV, HAND_MM_PER_REV, ODRIVE_STATE,
} from './geometry-config.js';
import {
    initTelemetryCharts, onTelemetryData, rebuildCharts, flashChart,
    clearChartGridHidden, setChartArmedStates,
} from './telemetry-charts.js';
import { initJogPanel, setJogPanelVisible,
         initSpeedLimitsPanel, setSpeedLimitsPanelVisible, resetSpeedLimitsForMode,
} from './jog-panel.js';
import { initTheme } from './theme.js';
import { emitEvent, EVENT_TYPES, eventsAreMuted } from './event-store.js';
import { createBallEventMapper } from './ball-events.js';
import { errorNames, formatAxisErrors } from './odrive-errors.js';
import { initCommandHistory } from './command-history.js';
import { initCameraPresets } from './camera-presets.js';
import { initTrailSettingsUi } from './trail-settings-ui.js';
import { initTrails, getTrailFeed } from './trails-scene.js';
import { initCameraPanel, cameraPanelOnHeartbeat, cameraPanelOnAutoStatus, setCameraPanelDisconnected } from './camera-panel.js';
import { initHandFanPanel, handFanPanelOnStatus, setHandFanPanelDisconnected } from './hand-fan-panel.js';
import { initImuUploadPanel, imuUploadPanelOnStatus, setImuUploadPanelDisconnected } from './imu-upload-panel.js';
import { initImuCharts, attachImuChartsReplay, imuChartsOnStatus, imuChartsRelayout } from './imu-charts.js';
import * as imuCore from './imu-charts-core.js';
import { initRecordsPanel, attachRecordsMenu } from './records-panel.js';
import { loadViewToggles, setViewToggle, toggleState } from './view-toggles.js';

// ---- Latest data stores ----
let latestCommandedLegs = null;  // leg_setpoint_echo data (6 legs, motor revs)

/** Human-readable labels for the fault flags we surface as event markers. */
const FAULT_LABELS = {
    has_fatal_odrive_error: 'ODrive Error',
    has_fatal_can_error:    'CAN Error',
    has_undervoltage:       'Undervoltage',
};

// ---- Initialisation ----

function init() {
    // 1. Init 3D viewer.  Scene-group registration order is the View-menu order.
    const container = document.getElementById('viewer-container');
    initViewer(container);
    initRigidBodyTriads();
    initCatchingConeModel();
    initStewartModel();
    initBallButlerModel();
    initPlumbLine();
    initMocapMarkers();
    initTrails();
    initTrailSettingsUi();

    // Register pickable meshes + wire the pick-to-flash bridge.  Models
    // init before this so their pickable lists are populated.
    registerPickables(getStewartPickables());
    registerPickables(getBallButlerPickables());
    onMeshPick((chartIdx) => flashChart(chartIdx));

    // 2. Init panels
    initAllPanels();
    // Wire header-click collapse on the persistent sidebar status panels.
    // BB + Catching Cone default collapsed and auto-expand/collapse on their
    // device's connect/disconnect edges (driven from panels.js).
    initCollapsiblePanels();

    // 2a. Init CAN traffic panel (left sidebar — own module, chart-heavy,
    //     same precedent as telemetry-charts).
    initCanTrafficPanel();

    // 2b. Init the UDP message-rate view of the topics panel (own module for
    //     the same reason: it owns a second view of a shared panel, and
    //     panels.js is already 1600 lines).  After initAllPanels() so the ROS
    //     topic monitor exists before the mode switch decides which one shows.
    initConsoleView();   // before the mode switch: applyMode() shows/hides it
    initUdpTrafficPanel();

    // 2c. Init the Hardware panel (board model + live firmware per device,
    //     below the Event Log).  Own module for the same reason as the two
    //     above; it renders its static MODEL rows immediately, so the panel is
    //     readable before rosbridge connects.
    initHardwareVersionsPanel();

    // 3. Init commands.  The old mode command buttons (Standby/SpaceMouse/
    //    Shell/GUI) are gone — jog + speed-limit panel visibility is driven
    //    by onControlMode / onOrchestratorState, and the speed-limit slider
    //    reset those buttons performed now lives in onControlMode.
    initCommands();

    // 3a. Init the state-machine minimap (needs the DOM + commands' publisher
    //     topic, nothing from the viewer).
    initStateMinimap();

    // 3b. Init the Wave camera record panel (overlay right of the collapsed
    //     minimap; DOM-only until camera/heartbeat arrives).
    initCameraPanel();
    initHandFanPanel();
    initImuUploadPanel();

    // 3c. Init the records panel (IDEA-3; HTTP only, so it shows while disconnected too).
    initRecordsPanel();

    // 4. Init scene menu
    initSceneMenu();

    // 5. Init resize handles + font size
    initLeftResizeHandle();
    initResizeHandle();
    initChartResizeHandle();
    initFontSize();

    // 6. Init telemetry charts, then the IMU chart group that shares their x axis
    initTelemetryCharts();
    initImuCharts();

    // 6a. Init jog panel + speed limits
    initJogPanel();
    initSpeedLimitsPanel();

    // 6b. Init theme toggle (runs after charts so the first rebuild picks
    //     up the saved palette without an unnecessary re-render).
    initTheme();

    // 6c. Init command / event history panel.
    initCommandHistory();

    // 6d. Replay (Phase 3): the mode singleton + lobby/picker/toast UI. Before ros.init() so the
    //     before-connected hook and state suppressor are armed ahead of the first connection edge.
    try {
        const replayMode = getReplayMode({ resetForSeek, blankDisconnectedState, getReplayLatches, restoreReplayLatches });
        initReplayUi(replayMode);
        attachConsoleReplay(replayMode);
        attachImuChartsReplay(replayMode);
    } catch (e) {
        console.error('Replay UI init failed; live GUI unaffected:', e);
    }

    // 7. Init ROS connection
    ros.onConnectionStateChange(onConnectionStateChange);
    ros.init();

    // 8. Subscribe to topics
    subscribeAll();

    // 9. Start topic monitor timers
    setInterval(updateTopicMonitor, 1000);

    // 10. Connection-quality indicator: 4 Hz tick on the robot_state age
    setInterval(updateConnectionQuality, 250);
}

// ---- Connection state UI ----

/**
 * 4 Hz update of the connection-quality badge.  The badge surfaces how
 * recently a robot_state landed — a useful proxy for end-to-end link
 * health (rosbridge → ROS2 → CAN node → us).  Thresholds:
 *   <  300 ms → "OK"     (green) — tracking the 100 Hz publisher fine
 *   <  1.0 s  → "Slow"   (amber) — stalls / GC pauses / WiFi blip
 *   ≥  1.0 s  → "Stale"  (red)   — link is effectively dead
 */
function updateConnectionQuality() {
    const el = document.getElementById('conn-quality');
    if (!el) return;
    if (lastRobotStateMs === 0) {
        // Before any robot_state has arrived — hide the badge so we don't
        // claim "Stale" on a clean connect just because the publisher is
        // ramping up.
        el.textContent = '';
        el.classList.remove('ok', 'slow', 'stale');
        return;
    }
    const ageMs = clock.now() - lastRobotStateMs;
    let label, klass;
    if (ageMs < 300)        { label = 'OK';    klass = 'ok'; }
    else if (ageMs < 1000)  { label = 'Slow';  klass = 'slow'; }
    else                    { label = 'Stale'; klass = 'stale'; }
    // Bake the age into the visible text — the parent #connection-status
    // has pointer-events: none, which can swallow the native title tooltip
    // depending on browser, so we don't rely on hover for the number.
    const ageStr = ageMs < 1000
        ? `${ageMs} ms`
        : `${(ageMs / 1000).toFixed(1)} s`;
    el.textContent = `${label} \u00b7 ${ageStr}`;
    el.classList.remove('ok', 'slow', 'stale');
    el.classList.add(klass);
}

/** Whether the rosbridge link was up at the last state-change callback.
 *  Lets us log (dis)connect events only on genuine up/down edges: while ROS
 *  is down the reconnect loop oscillates connecting↔disconnected every 2 s,
 *  and none of those transitions cross "up" — so the Event Log doesn't
 *  flood during an outage. */
let rosLinkWasUp = false;

function onConnectionStateChange(state) {
    const isUp = (state === 'connected');
    if (isUp !== rosLinkWasUp) {
        rosLinkWasUp = isUp;
        emitEvent({
            type: EVENT_TYPES.CONNECTION,
            label: isUp ? 'ROS2 connected' : 'ROS2 disconnected',
            detail: isUp
                ? 'rosbridge websocket established'
                : 'rosbridge websocket lost — retrying every 2 s',
        });
    }

    // CAN traffic panel: blank its readouts/dots and FREEZE its chart x-window
    // while the websocket is down, so the pre-disconnect traffic history stays
    // on screen instead of scrolling off the left edge. Driven for every state
    // (not just the down edge) and placed above the DOM early-return below so
    // a missing status-dot element can't silently skip it.
    setCanTrafficRosLink(isUp);
    // Same treatment for the UDP view: with the websocket down there is no
    // source of truth for the link's counters, so its rates must blank rather
    // than keep differencing a ring whose newest sample is however old the
    // outage is.
    setUdpTrafficRosLink(isUp);
    // Hardware panel: unlike the two above it KEEPS its values while the
    // websocket is down — a firmware version is a constant, so the last read
    // stays the best answer available.  This only lights the STALE badge, so
    // the operator reads them as last-known rather than live.
    setHardwareVersionsRosLink(isUp);

    const dot = document.getElementById('conn-dot');
    const text = document.getElementById('conn-text');
    if (!dot || !text) return;

    switch (state) {
        case 'connected':
            dot.className = 'status-dot connected';
            text.textContent = 'Connected';
            startTopicDiscovery();
            break;
        case 'connecting':
            dot.className = 'status-dot disconnected';
            text.textContent = 'Connecting...';
            break;
        case 'disconnected':
            dot.className = 'status-dot disconnected';
            text.textContent = 'Disconnected';
            blankDisconnectedState();
            stopTopicDiscovery();
            break;
    }
}

/**
 * The disconnect-branch blanking: every handler latch and panel the
 * disconnected state resets. Shared by the live disconnect edge and the
 * replay seek reset (resetForSeek); behaviour for live is unchanged.
 */
export function blankDisconnectedState() {
    setRobotAxisStates([]);
    plumbLineReset();   // redrawn by the next mocap/status (5 Hz live; the seek baseline in replay)
    // Live disconnect only: a replay seek runs this via resetForSeek and the replay
    // trail window owns the trails there (D4).
    if (!clock.isReplay()) { const f = getTrailFeed(); if (f) f.reset(); }
    // Drop the freshness latch so we don't claim "Stale" against
    // the *previous* session's clock when reconnect happens.
    lastRobotStateMs = 0;
    // Drop the state-transition latch too — any state change that
    // happened during disconnect shouldn't be emitted as a fake
    // event with the reconnect timestamp.
    lastOrchestratorState = null;
    // Re-baseline the cone catch counter for the same stale-reconnect
    // reason: a catch that lands during the websocket outage must not
    // flash green on reconnect (the cone panel only re-baselined on a
    // cone-reported-offline heartbeat, which never arrives while the
    // bridge is down). Idempotent + safe if the cone was never connected.
    setCatchingConeDisconnected();
    updateCatchingCone([]);
    // A full websocket drop takes the whole ROS graph — including the
    // Ball Butler heartbeat — down, so treat BB as disconnected too:
    // blanks its readouts and auto-collapses the panel on the same
    // disconnect edge that Catching Cone uses (consistency + no frozen
    // stale readouts). Idempotent if BB was never connected.
    setBBDisconnected();
    // (The ball-in-hand pill needs no disconnect handling: a websocket
    // drop stops /hand_telemetry, and the 1 s HAND_TELEM_TIMEOUT_MS
    // watchdog below drives the pill to UNKNOWN within one period.)
    // Drop the control-mode latch so a reconnect re-arms the speed-limit
    // reset on the next mode-entry edge instead of treating the first
    // post-reconnect message as "same mode".
    lastControlMode = null;
    // Reset the BB calibration indicator for the same stale-latch
    // reason. "Calibrated" is set by a latched event (bb/calibration_result
    // from mocap_node) that is never re-published to say a session ended;
    // a long-lived GUI tab that outlives ROS relaunches would otherwise
    // show the previous session's "Calibrated" against a fresh,
    // uncalibrated BB. A websocket drop means the whole graph (mocap_node
    // included) is gone, so calibration state is unknown → show the safe
    // default. A same-session blip self-heals via resubscribeAll() on
    // reconnect (the still-latched success=true is re-delivered).
    resetBBCalibration();
    setBallButlerCalibration(null);
    setJogPanelVisible(false);
    setSpeedLimitsPanelVisible(false);
    // Wave camera record panel: the heartbeat is gone with the graph, so
    // blank it rather than freeze a recording readout.
    setCameraPanelDisconnected();
    // Hand fan: same reasoning, never freeze an ON/OFF that may no longer be true.
    setHandFanPanelDisconnected();
    setImuUploadPanelDisconnected();
}

/**
 * Replay seek reset (replay design § 4 step 3): clear every handler latch —
 * the fault latches the live disconnect deliberately keeps included — then
 * re-run the disconnect blanking and the minimap's disconnected handling,
 * WITHOUT a CONNECTION event. bbCalibrationInitialSkipped is set so the
 * baseline calibration_result is placed but a later recorded one is an event.
 * The replay engine calls this through its onResetForSeek hook; the CAN/UDP
 * rings and the replay event store are reset by the replay mode module.
 */
export function resetForSeek() {
    for (const key of Object.keys(lastFaultFlags)) lastFaultFlags[key] = null;
    lastMotorErrorMasks.clear();
    lastOrchestratorState = null;
    lastControlMode = null;
    lastRobotStateMs = 0;
    bbCalibrationInitialSkipped = true;
    // Data latches the cleared watchdogs would otherwise leave stale; the
    // seek baseline re-dispatches both topics.
    latestCommandedLegs = null;
    latestHandTelemetry = null;
    blankDisconnectedState();
    minimapResetForSeek();
    updateCommandStates();   // fenced -> every command button disabled even if no orchestrator_state is dispatched
}

/** Live latches replay entry would clobber (resetForSeek sets them); mode.js saves/restores. */
export function getReplayLatches() { return { bbCalibrationInitialSkipped }; }
export function restoreReplayLatches(saved) {
    if (saved) bbCalibrationInitialSkipped = !!saved.bbCalibrationInitialSkipped;
}

// ---- ROS subscriptions ----

// Named handlers: tests/ros/test_gui_replay_policy.py parses each subscribe call in
// subscribeAll() as (topic, type, HANDLER-IDENTIFIER, throttle), so an arrow function here
// would hide the topic from the throttle contract.
function onRobotFrameMsg(m) { recordTopicMessage('robot_frame'); onRobotFrame(m); }
function onMocapStatusMsg(m) {
    recordTopicMessage('mocap/status');
    reportMocapFrameHz(m);
    onMocapStatus(m);
    plumbLineOnMocapStatus(m);
}
// mocap_node reports the QTM frame rate in mocap/status values (`qtm_frame_hz`); the
// monitor rows for the unspied 300 Hz topics display it (panels.js REPORTED_TOPICS).
function reportMocapFrameHz(msg) {
    const vals = (msg && msg.values) || [];
    for (let i = 0; i < vals.length; i++) {
        if (vals[i].key === 'qtm_frame_hz') { setReportedMocapRate(parseFloat(vals[i].value)); return; }
    }
}

function subscribeAll() {
    // Robot state (100Hz -> throttle to 20Hz = 50ms)
    ros.subscribe('robot_state', 'jugglebot_interfaces/msg/RobotState', onRobotState, 50);

    // BB heartbeat (10Hz, no throttle)
    ros.subscribe('bb/heartbeat', 'jugglebot_interfaces/msg/BallButlerHeartbeat', onBBHeartbeat, 0);

    // Catching cone heartbeat (10Hz) + timing results (per catch)
    ros.subscribe('cone/heartbeat', 'jugglebot_interfaces/msg/CatchingConeHeartbeat', onConeHeartbeat, 0);
    ros.subscribe('cone/timing_result', 'jugglebot_interfaces/msg/CatchTimingResult', onConeTimingResult, 0);

    // Wave camera adapter heartbeat (10Hz, no throttle) - record panel
    ros.subscribe('camera/heartbeat', 'jugglebot_interfaces/msg/WaveCameraHeartbeat', cameraPanelOnHeartbeat, 0);
    // Record each Attempt: the node's toggle state + EDGE-mode warning (1 Hz)
    ros.subscribe('camera/auto_record', 'diagnostic_msgs/msg/DiagnosticStatus', cameraPanelOnAutoStatus, 0);

    // Hand fan status (1 Hz, no throttle) - SYSTEM indicator and Platform Control toggle
    ros.subscribe('hand_fan/status', 'jugglebot_interfaces/msg/HandFanStatus', handFanPanelOnStatus, 0);
    ros.subscribe('platform_imu/status', 'diagnostic_msgs/msg/DiagnosticStatus', imuUploadPanelOnStatus, 0);
    // IMU charts: a finished upload refreshes the capture list (second callback on the same topic)
    ros.subscribe('platform_imu/status', 'diagnostic_msgs/msg/DiagnosticStatus', imuChartsOnStatus, 0);

    // Orchestrator state (on change)
    ros.subscribe('orchestrator_state', 'std_msgs/msg/String', onOrchestratorState, 0);

    // can-hub bridge firmware instrumentation (1 Hz) — per-bus CAN traffic panel
    ros.subscribe('profile', 'diagnostic_msgs/msg/DiagnosticStatus', onProfile, 0);

    // can-hub link/bus health (10 Hz, cheap KeyValue parse) — CAN health dots
    ros.subscribe('link_status', 'diagnostic_msgs/msg/DiagnosticStatus', onLinkStatus, 0);

    // Per-message-type UDP link census (1 Hz cumulative counters) — the topics
    // panel's UDP view.  NOT throttled: throttling would drop counter samples
    // and widen the effective differencing interval, and at 1 Hz × ~50 rows it
    // is one of the cheapest subscriptions on the page.
    ros.subscribe('udp_diag', 'diagnostic_msgs/msg/DiagnosticStatus', onUdpDiag, 0);

    // Time-sync anchor discipline (~1 message per 30 s) — the UDP panel's
    // 'anchor rtt', the only live latency in ms this system publishes.  NOT
    // throttled: at ~0.03 Hz a throttle could only ever drop samples.
    ros.subscribe('clock_diag', 'diagnostic_msgs/msg/DiagnosticStatus', onClockDiag, 0);

    // ROS log (/rosout, measured 5-11 msg/s on the 2026-10 bags) -> the topics panel's
    // CONSOLE view.  Subscribed from page load into a capped ring so history exists when
    // the operator opens CONSOLE.  NOT throttled (a throttle would drop lines) and read-only.
    // rosbridge decodes it (JSON), so it MUST be in GUI_SUBSCRIBED_TOPICS below.
    ros.subscribe('rosout', 'rcl_interfaces/msg/Log', consoleOnLog, 0);

    // Hand telemetry (500Hz -> throttle to 10Hz = 100ms)
    ros.subscribe('hand_telemetry', 'jugglebot_interfaces/msg/HandTelemetryMessage', onHandTelemetry, 100);

    // Mocap data — markers + connection/alignment status. Subscribes mocap_node's 20 Hz
    // COPY (every 15th frame; BUG-21 option 1, 2026-10-28), NOT the 300 Hz /mocap_data:
    // rosbridge deserialises every message before applying a client throttle, so the
    // throttle saved nothing. Replay still feeds the bag's /mocap_data here via the
    // alias in ros-bridge.js dispatchLocal(). Throttle 0: the copy's 20 Hz IS the
    // throttle, and a 50 ms throttle on a 50 ms-period stream beats against its
    // jitter and halves the rate (measured 10 Hz on the replica, 2026-10-28). The
    // replay policy keeps /mocap_data at 50 ms for the bag's 300 Hz original.
    ros.subscribe('gui/mocap_data', 'jugglebot_interfaces/msg/MocapDataMulti', onMocapData, 0);

    // Measured robot frame (latched PoseStamped, QTM world mm + yaw quaternion):
    // anchors the Stewart model in the world-fixed scene.
    ros.subscribe('robot_frame', 'geometry_msgs/msg/PoseStamped', onRobotFrameMsg, 0);
    // Mocap status (5 Hz): robot-frame settled/move keys -> pill detail + move banner
    ros.subscribe('mocap/status', 'diagnostic_msgs/msg/DiagnosticStatus', onMocapStatusMsg, 0);

    // Tracked balls — trails + ball spheres (published at the mocap frame rate while a ball is
    // tracked, ~200Hz -> throttle to 50Hz = 20ms)
    ros.subscribe('balls', 'jugglebot_interfaces/msg/BallStateArray', onBalls, 20);

    // Rigid body poses — for rendering coordinate axes: mocap_node's 20 Hz copy (see
    // gui/mocap_data above); replay aliases the bag's /rigid_body_poses onto it.
    // Throttle 0 for the same reason as gui/mocap_data.
    ros.subscribe('gui/rigid_body_poses', 'jugglebot_interfaces/msg/RigidBodyPoses', onRigidBodyPoses, 0);

    // Commanded leg setpoints — accepted u0 echoed by teensy_bridge_node from
    // the :5557 funnel (trajectory_node is its sole binder since run_mpc.py
    // was removed 2026-09-01). (~40Hz -> throttle to 20Hz = 50ms)
    ros.subscribe('leg_setpoint_echo', 'std_msgs/msg/Float64MultiArray', onLegSetpointEcho, 50);

    // Control mode (on change) — used to show/hide jog panel
    ros.subscribe('control_mode_topic', 'std_msgs/msg/String', onControlMode, 0);

    // Motion planner diagnostics (500Hz -> throttle to 5Hz = 200ms)
    ros.subscribe('motion/diagnostics', 'diagnostic_msgs/msg/DiagnosticStatus', onMotionDiagnostics, 200);

    // BB calibration in force (latched — last value available to late subscribers;
    // a failed sweep never replaces a success on it)
    ros.subscribe('bb/calibration_result', 'jugglebot_interfaces/msg/BallButlerCalibrationResult', onBBCalibrationResult, 0);
    // Every sweep's outcome (latched): the event log + the failure note
    ros.subscribe('bb/calibration_attempt', 'jugglebot_interfaces/msg/BallButlerCalibrationResult', onBBCalibrationAttempt, 0);

    // Juggle attempt start / refusal / end from skill_node, whatever sent the
    // goal (GUI or terminal) — Event Log entries + chart markers.  Unthrottled:
    // each message is a discrete event.
    ros.subscribe('skills/attempt', 'diagnostic_msgs/msg/DiagnosticStatus', minimapOnSkillAttempt, 0);
}

// ---- Topic handlers ----

// Mocap connection status
let mocapConnTimeout = null;
const MOCAP_CONN_TIMEOUT_MS = 2000;

/** Wall-clock ms of the most recent robot_state we received.  Drives the
 *  connection-quality indicator next to the connection-status dot. */
let lastRobotStateMs = 0;

/** Last-seen fault flags — we emit a fault event only on false→true edges. */
const lastFaultFlags = {
    has_fatal_odrive_error: null,
    has_fatal_can_error: null,
    has_undervoltage: null,
};

/** Axis-index → label for the per-axis ODrive error rows (robot_state's
 *  positional motor_states layout: 0-5 legs, 6 hand, 7/8 Ball Butler). */
const MOTOR_AXIS_LABELS = [
    'leg 0', 'leg 1', 'leg 2', 'leg 3', 'leg 4', 'leg 5',
    'hand', 'bb_pitch', 'bb_hand',
];

/** axis index → `${active_errors}/${disarm_reason}` as last seen.  Drives the
 *  per-axis ODrive error rows in the event log: the three boolean flags above
 *  say only THAT something faulted, never which axis or which condition. */
const lastMotorErrorMasks = new Map();

function onRobotState(msg) {
    recordTopicMessage('robot_state');
    lastRobotStateMs = clock.now();
    minimapOnRobotState(msg);  // cheap field copies only (20 Hz throttled)
    const motors = msg.motor_states || [];

    // Update panels
    updateMotorGrid(motors);
    updateFlags(msg);

    // Fault-transition events (false → true only; we don't log clears as
    // "events" to keep the marker forest readable, though we do reset the
    // latch on true → false so the next fault re-triggers an event).
    for (const key of Object.keys(lastFaultFlags)) {
        const now = !!msg[key];
        const prev = lastFaultFlags[key];
        if (prev === false && now === true) {
            emitEvent({
                type: EVENT_TYPES.FAULT,
                label: FAULT_LABELS[key] || key,
                detail: `Fault rising edge on ${key}`,
            });
        }
        lastFaultFlags[key] = now;
    }

    // Per-axis ODrive error rows.  The three boolean flags above cover the
    // CAN/undervoltage/fatal channels but collapse everything else to "ODrive
    // Error"; these rows name the axis and decode BOTH masks, which is the only
    // way an event-log reader learns that (say) leg 0 spun out.  Change-detected
    // on the (active, disarm) tuple so a persisting fault emits one row, not one
    // per 100 Hz sample, while a fault that CHANGES (a second bit sets, or the
    // active mask self-heals leaving a sticky disarm_reason) emits a fresh row.
    //
    // Only a change TO a non-zero state is news — a mask returning to 0/0 is a
    // clear, and clears stay out of the event log for the same reason the flag
    // events above skip them (marker-forest readability); the fault dots below
    // already show live state.  The first sample for an axis is a BASELINE, not
    // an event: without that, every page load / reconnect would replay every
    // standing error as if it had just happened.
    for (let i = 0; i < Math.min(motors.length, 9); i++) {
        const m = motors[i];
        const active = (m.active_errors >>> 0);
        const disarm = (m.disarm_reason >>> 0);
        const key = `${active}/${disarm}`;
        const prev = lastMotorErrorMasks.get(i);
        if (prev !== undefined && prev !== key && (active !== 0 || disarm !== 0)) {
            // `active_errors` self-heals, `disarm_reason` stays sticky, so the
            // sticky mask is the fallback once the active one has cleared.
            // Headline gets one name + `…`; the hover title holds both decoded.
            const axis = MOTOR_AXIS_LABELS[i] || `axis ${i}`;
            const activeNames = errorNames(active);
            const names = activeNames.length ? activeNames : errorNames(disarm);
            const first = names.length
                ? ` ${names[0]}${names.length > 1 ? '…' : ''}` : '';
            emitEvent({
                type: EVENT_TYPES.FAULT,
                label: `ODRIVE ERROR: ${axis}${first}`,
                detail: formatAxisErrors(active, disarm),
            });
        }
        lastMotorErrorMasks.set(i, key);
    }
    // The bridge drops back to 7 axes when Ball Butler goes dark/stale (the same
    // honest-silence shrink the fault dots handle below).  Forget the baselines
    // for the axes that vanished: keeping them would compare a stale pre-blackout
    // mask against the first post-reconnect sample and emit a phantom "change"
    // for a fault that never moved.  Re-appearance re-baselines instead.
    for (const idx of Array.from(lastMotorErrorMasks.keys())) {
        if (idx >= motors.length) lastMotorErrorMasks.delete(idx);
    }

    // Per-motor fault viz — red pulse on rising edge, steady red while the
    // fault persists.  A motor is faulted when either the ODrive errors or
    // the disarm reason bitfields are non-zero.
    for (let i = 0; i < Math.min(motors.length, 9); i++) {
        const m = motors[i];
        const faulted = (m.active_errors !== 0) || (m.disarm_reason !== 0);
        if (i <= 5)      setLegFault(i, faulted);
        else if (i === 6) setHandFault(faulted);
        else if (i === 7) setBBPitchFault(faulted);
        else if (i === 8) setBBHandFault(faulted);
    }
    // The bridge appends the BB entries ([7]/[8]) only while BB is live and
    // drops back to 7 axes when it goes dark/stale (honest-silence gate). On
    // that shrink the loop above never revisits 7/8, so a lit fault dot would
    // freeze red forever — clear explicitly: no data is "unknown", never a
    // frozen last value (same discipline as the tracking-error panel).
    if (motors.length < 8) setBBPitchFault(false);
    if (motors.length < 9) setBBHandFault(false);

    // CAD: IDLE breathes, CLOSED_LOOP stays solid. Chart pills remain violet.
    setRobotAxisStates(motors);
    const armed = [];
    for (let i = 0; i < 9; i++) {
        armed.push(i < motors.length &&
                   motors[i].current_state === ODRIVE_STATE.CLOSED_LOOP);
    }
    setChartArmedStates(armed);

    // Feed telemetry charts
    onTelemetryData(motors, latestCommandedLegs, latestHandTelemetry);

    // Update 3D model via FK from motor feedback (always)
    if (motors.length >= 6) {
        const motorRevs = motors.slice(0, 6).map(m => m.pos_estimate);
        const result = legLengthsToPose(motorRevs);

        if (result.converged) {
            const platCentre = [
                result.pos[0],
                result.pos[1],
                result.pos[2] + INITIAL_HEIGHT_MM,
            ];

            // Hand extension: convert motor rev to mm with the HAND spool
            // gain.  This used to divide by MM_TO_REV[0] — the LEG factor
            // (70.5 mm/rev vs the hand's 31.6), so the 3D hand rendered its
            // travel ~2.2x too long and hit the top of its stroke at less
            // than half the commanded extension.
            let handExtMM = 0;
            if (motors.length >= 7) {
                handExtMM = motors[6].pos_estimate * HAND_MM_PER_REV;
            }

            updateStewartPose(result.platNodes, platCentre, handExtMM, result.R);
        }
    }

    // Tracking-error panel — updated on EVERY robot_state so a stale or
    // absent commanded source reads as an explicit unknown ('--'), never as
    // a frozen last value or a fake-perfect 0/green.  Each slot is gated on
    // ITS OWN source: legs need a fresh leg echo (latestCommandedLegs is
    // nulled by the 1 s staleness watchdog below), the hand needs
    // hand_telemetry — one source going away must not freeze or fabricate
    // the other's readout.
    if (motors.length >= 6) {
        const errors = [];
        for (let i = 0; i < 6; i++) {
            if (latestCommandedLegs) {
                const cmdRev = latestCommandedLegs[i] || 0;
                const measRev = motors[i].pos_estimate;
                const errorRev = cmdRev - measRev;
                const errorMM = errorRev / MM_TO_REV[i];
                errors.push(errorMM);
            } else {
                errors.push(null);  // leg echo stale/absent — unknown
            }
        }

        // Hand error in revs — commanded side from hand_telemetry.pos_cmd
        // (the sniffed HAND_CMD_ECHO Set_Input_Pos, revs), measured side from
        // motor 6 pos_estimate (revs); updateTrackingError expects rev for the
        // hand slot. (The old source, latestCommandedLegs[6], was leg-0 vel_ff
        // in the 18-value leg_lengths_topic layout — garbage — and doesn't
        // exist in the 6-value leg_setpoint_echo.)
        if (motors.length >= 7 && latestHandTelemetry) {
            errors.push((latestHandTelemetry.pos_cmd || 0) - motors[6].pos_estimate);
        } else {
            errors.push(null);  // no hand telemetry — unknown, NOT 0/green
        }
        updateTrackingError(errors);
    }
}

function onBBHeartbeat(msg) {
    recordTopicMessage('bb/heartbeat');
    updateBBPanel(msg);
    bbAimOnHeartbeat(msg);
    if (msg.connected) {
        updateBallButler(msg.yaw_deg, msg.pitch_deg, msg.hand_pos_mm);
    }
}

function onConeHeartbeat(msg) {
    recordTopicMessage('cone/heartbeat');
    updateConeHeartbeat(msg);
}

function onConeTimingResult(msg) {
    recordTopicMessage('cone/timing_result');
    updateConeTimingResult(msg);
}

/** Previous orchestrator_state payload — used to detect transitions so we
 *  only emit an event on change (the topic re-publishes continuously). */
let lastOrchestratorState = null;

function onOrchestratorState(msg) {
    recordTopicMessage('orchestrator_state');
    updateOrchestratorState(msg.data);
    updateCommandStates();
    bbAimOnOrchestratorState(msg.data);
    minimapOnOrchestratorState(msg.data);

    if (msg.data !== lastOrchestratorState) {
        if (lastOrchestratorState !== null) {
            emitEvent({
                type: EVENT_TYPES.STATE,
                label: msg.data,
                detail: `State: ${lastOrchestratorState} \u2192 ${msg.data}`,
            });
        }
        lastOrchestratorState = msg.data;
    }

    // Show/hide jog + speed limits panels based on sub-mode (backup for control_mode_topic)
    const parts = msg.data.split(':');
    const sub = (parts[1] || '').toUpperCase();
    setJogPanelVisible(sub === 'GUI');
    setSpeedLimitsPanelVisible(sub === 'GUI' || sub === 'SPACEMOUSE');
}

function onProfile(msg) {
    recordTopicMessage('profile');
    canTrafficOnProfile(msg);
}

function onLinkStatus(msg) {
    recordTopicMessage('link_status');
    // Thin router: fan out to consumers.
    canTrafficOnLinkStatus(msg);
    minimapOnLinkStatus(msg);
    udpTrafficOnLinkStatus(msg);
    hardwareVersionsOnLinkStatus(msg);
}

function onUdpDiag(msg) {
    recordTopicMessage('udp_diag');
    udpTrafficOnDiag(msg);
}

function onClockDiag(msg) {
    recordTopicMessage('clock_diag');
    udpTrafficOnClockDiag(msg);
}

let latestHandTelemetry = null;
let handTelemTimeout = null;
/** /hand_telemetry is throttled to 10 Hz here, so 1 s is ten missed messages. */
const HAND_TELEM_TIMEOUT_MS = 1000;

function onHandTelemetry(msg) {
    recordTopicMessage('hand_telemetry');
    latestHandTelemetry = msg;
    updateBallHeld(msg);
    // Ball-pill staleness watchdog (the setMocapConnected idiom below). The
    // message's own ball_held_valid covers a dead BRIDGE — the node keeps
    // publishing and says "I can't vouch for this". It cannot cover a dead
    // PUBLISHER: if teensy_bridge_node dies (or the subscription drops) the
    // pill would freeze on its last HELD forever, which is exactly the failure
    // the tri-state exists to prevent. No message ⇒ UNKNOWN.
    if (handTelemTimeout) clock.clearTimeout(handTelemTimeout);
    handTelemTimeout = clock.setTimeout(() => updateBallHeld(null), HAND_TELEM_TIMEOUT_MS);
}

function onMocapData(msg) {
    recordTopicMessage('gui/mocap_data');
    // gui/mocap_data arriving means QTM connection is live
    setMocapConnected(true);
    if (mocapConnTimeout) clock.clearTimeout(mocapConnTimeout);
    mocapConnTimeout = clock.setTimeout(() => {
        setMocapConnected(false);
        setMocapAligned(false);
        updateMocapMarkers([]); // clear markers when disconnected
        // Live only: in replay the columns window owns the trails (D4).
        if (!clock.isReplay()) { const f = getTrailFeed(); if (f) f.reset(); }
    }, MOCAP_CONN_TIMEOUT_MS);

    // Alignment flag from the message
    setMocapAligned(!!msg.aligned);

    // Render markers in 3D viewer
    const markers = msg.markers || [];
    updateMocapMarkers(markers);

    // Trails: live only. In replay this handler runs as a state-render dispatch and the columns
    // feeder is the single trail writer (D4).
    if (!clock.isReplay()) {
        const feed = getTrailFeed();
        if (feed) {
            const t = clock.now() / 1000;
            feed.beginMocap(t);
            for (let i = 0; i < markers.length; i++) {
                const m = markers[i];
                feed.marker(t, m.label || '', m.position.x, m.position.y, m.position.z);
            }
            feed.endMocap(t);
        }
    }
}

// Throw / Catch chart markers from the tracker stream (ball-events.js), live and in replay (the policy
// dispatches /balls to this handler as a state-edge topic). Chart-only event types, never in the Event Log list.
const ballEvents = createBallEventMapper();

function onBalls(msg) {
    recordTopicMessage('balls');
    for (const ev of ballEvents.map(msg.balls || [], {
        nowSec: clock.now() / 1000, replay: clock.isReplay(), muted: eventsAreMuted(),
    })) emitEvent(ev);
    // Live only (D4): replay's columns feeder writes the ball tracks.
    if (clock.isReplay()) return;
    const feed = getTrailFeed();
    if (!feed) return;
    const t = clock.now() / 1000;
    const balls = msg.balls || [];
    feed.beginBalls(t);
    for (let i = 0; i < balls.length; i++) {
        const b = balls[i];
        feed.ball(t, b.id, b.status, b.position.x, b.position.y, b.position.z);
    }
    feed.endBalls(t);
}

function onRigidBodyPoses(msg) {
    recordTopicMessage('gui/rigid_body_poses');
    const bodies = msg.bodies || [];
    updateRigidBodyAxes(bodies);
    updateCatchingCone(bodies);

    // NOTE: BB's 3D placement comes from bb/calibration_result, not this pose.
}

// Commanded-leg staleness watchdog (mirrors the mocap-connection pattern):
// without it a stopped setpoint stream would leave the last commanded value
// cached forever, flatlining the dashed Pos (cmd) series at a stale value.
// Clearing the cache makes the series gap out (NaN) instead.
let legEchoTimeout = null;
const LEG_ECHO_TIMEOUT_MS = 1000;

function onLegSetpointEcho(msg) {
    recordTopicMessage('leg_setpoint_echo');
    minimapOnLegSetpointEcho(msg);  // feeds the teardown quiescence wait
    latestCommandedLegs = msg.data;
    if (legEchoTimeout) clock.clearTimeout(legEchoTimeout);
    legEchoTimeout = clock.setTimeout(() => {
        latestCommandedLegs = null;
    }, LEG_ECHO_TIMEOUT_MS);
}

/** Last control_mode payload — lets us reset the speed-limit sliders only on
 *  a genuine mode-CHANGE edge (a re-published same-mode message must not
 *  clobber sliders the user has since adjusted). */
let lastControlMode = null;

function onControlMode(msg) {
    recordTopicMessage('control_mode_topic');
    minimapOnControlMode(msg.data);
    const mode = msg.data;
    setJogPanelVisible(mode === 'GUI');
    setSpeedLimitsPanelVisible(mode === 'GUI' || mode === 'SPACEMOUSE');
    // Reset the speed-limit sliders to defaults when ENTERING a slider-bearing
    // mode.  This side effect used to fire from the (now-removed) mode command
    // buttons; it moves here so a state-machine-driven mode change still resets
    // the limits.  Edge-gated on lastControlMode so continuous re-publishes of
    // the same mode don't fight the user's slider edits.
    if (mode !== lastControlMode) {
        if (mode === 'GUI' || mode === 'SPACEMOUSE') {
            resetSpeedLimitsForMode(mode.toLowerCase());
        }
        lastControlMode = mode;
    }
}

function onMotionDiagnostics(msg) {
    recordTopicMessage('motion/diagnostics');
    updateMotionPanel(msg);
}

/** bb/calibration_result — the calibration IN FORCE (keep-last-good,
 *  2026-10-10: mocap_node never latches a failure over a success here). It
 *  drives the indicator and BB's 3D placement; the event log follows
 *  bb/calibration_attempt, so one sweep is one event. */
function onBBCalibrationResult(msg) {
    recordTopicMessage('bb/calibration_result');
    updateBBCalibration(msg);
    setBallButlerCalibration(msg);
}

/** bb/calibration_attempt is latched — the first message that lands in a
 *  short window after GUI init is the stale history record and is dropped
 *  so reloading doesn't plant a phantom marker.  Any message after the
 *  window is a genuine live publish and is emitted as an event.  Message
 *  type has no header.stamp, so we can't gate on message age directly. */
const BB_CALIBRATION_STALE_WINDOW_MS = 1000;
const guiInitTimeMs = Date.now(); // wall-clock: init-time: GUI-init latch for latched calibration
let bbCalibrationInitialSkipped = false;

function onBBCalibrationAttempt(msg) {
    recordTopicMessage('bb/calibration_attempt');
    // The note uses every message, incl. the latched one the event log skips.
    updateBBCalibrationAttempt(msg);
    // Skip the latched-stale message during the wall-clock init window OR
    // while no real telemetry has arrived yet — `lastRobotStateMs === 0`
    // catches slow-handshake cases where the latched message lands after
    // the 1 s window but before the link is genuinely live.
    if (!bbCalibrationInitialSkipped &&
        ((Date.now() - guiInitTimeMs) < BB_CALIBRATION_STALE_WINDOW_MS || // wall-clock: init-time: GUI-init latch for latched calibration
         lastRobotStateMs === 0)) {
        bbCalibrationInitialSkipped = true;
        return;
    }
    bbCalibrationInitialSkipped = true;
    const success = msg && msg.success !== false;
    emitEvent({
        type: EVENT_TYPES.CALIBRATION,
        label: success ? 'BB calibrated' : 'BB calibration failed',
        detail: msg && msg.message ? String(msg.message) : '',
    });
}

// ---- Scene menu ----

function initSceneMenu() {
    const toggle = document.getElementById('scene-menu-toggle');
    const dropdown = document.getElementById('scene-menu-dropdown');
    if (!toggle || !dropdown) return;

    toggle.addEventListener('click', () => {
        dropdown.classList.toggle('open');
    });

    // Close on click outside
    document.addEventListener('click', (e) => {
        if (!e.target.closest('#scene-menu')) {
            dropdown.classList.remove('open');
        }
    });

    // Populate after a short delay to let groups register
    setTimeout(() => {
        dropdown.innerHTML = '';
        let viewStore = null;
        try { viewStore = window.localStorage; } catch (_e) { /* blocked site data */ }
        const viewSaved = loadViewToggles(viewStore);   // BUG-31: View toggles survive a refresh
        for (const [name, obj] of Object.entries(sceneGroups)) {
            const label = document.createElement('label');
            label.className = 'scene-toggle';

            const checkbox = document.createElement('input');
            checkbox.type = 'checkbox';
            obj.visible = toggleState(viewSaved, name, obj.visible);
            checkbox.checked = obj.visible;
            checkbox.addEventListener('change', () => {
                obj.visible = checkbox.checked;
                setViewToggle(viewStore, name, checkbox.checked);  // re-reads: keeps other tabs' choices
            });

            label.appendChild(checkbox);
            label.appendChild(document.createTextNode(name));
            dropdown.appendChild(label);
        }
        const legend = document.createElement('div');
        legend.className = 'scene-menu-section';
        legend.innerHTML = '<div class="scene-menu-heading">Axis status</div>' +
            '<div>Breathing: IDLE</div><div>Steady bright: CLOSED_LOOP</div>' +
            '<div>Red: fault</div><div>Dim: unknown / other state</div>';
        dropdown.appendChild(legend);
        // Camera presets append below the scene-group toggles — run here
        // so they aren't wiped by the `dropdown.innerHTML = ''` above.
        initCameraPresets();
        attachRecordsMenu(dropdown);   // "<Pattern>" row toggles under the "Records" heading (IDEA-3, IDEA-7)
    }, 100);
}

// ---- Left sidebar resize handle ----

const LEFT_SIDEBAR_MIN = 200;
const LEFT_SIDEBAR_MAX_PCT = 0.3;
const LEFT_SIDEBAR_STORAGE_KEY = 'jugglebot-left-sidebar-width';

function initLeftResizeHandle() {
    const handle = document.getElementById('left-resize-handle');
    const app = document.getElementById('app');
    if (!handle || !app) return;

    // Restore saved width
    const saved = localStorage.getItem(LEFT_SIDEBAR_STORAGE_KEY);
    if (saved) {
        const w = parseInt(saved, 10);
        if (w >= LEFT_SIDEBAR_MIN) {
            app.style.setProperty('--left-sidebar-width', w + 'px');
        }
    }

    let dragging = false;

    function onPointerDown(e) {
        dragging = true;
        handle.classList.add('active');
        handle.setPointerCapture(e.pointerId);
        document.body.style.cursor = 'col-resize';
        document.body.style.userSelect = 'none';
        e.preventDefault();
    }

    function onPointerMove(e) {
        if (!dragging) return;
        const maxWidth = Math.floor(window.innerWidth * LEFT_SIDEBAR_MAX_PCT);
        let newWidth = e.clientX;
        newWidth = Math.max(LEFT_SIDEBAR_MIN, Math.min(maxWidth, newWidth));
        app.style.setProperty('--left-sidebar-width', newWidth + 'px');
    }

    function onPointerUp() {
        if (!dragging) return;
        dragging = false;
        handle.classList.remove('active');
        document.body.style.cursor = '';
        document.body.style.userSelect = '';

        // Persist
        const current = getComputedStyle(app).getPropertyValue('--left-sidebar-width').trim();
        localStorage.setItem(LEFT_SIDEBAR_STORAGE_KEY, parseInt(current, 10));
    }

    handle.addEventListener('pointerdown', onPointerDown);
    document.addEventListener('pointermove', onPointerMove);
    document.addEventListener('pointerup', onPointerUp);
}

// ---- Right sidebar resize handle ----

const SIDEBAR_MIN = 280;
const SIDEBAR_STORAGE_KEY = 'jugglebot-sidebar-width';

function initResizeHandle() {
    const handle = document.getElementById('resize-handle');
    const app = document.getElementById('app');
    if (!handle || !app) return;

    // Restore saved width
    const saved = localStorage.getItem(SIDEBAR_STORAGE_KEY);
    if (saved) {
        const w = parseInt(saved, 10);
        if (w >= SIDEBAR_MIN) {
            app.style.setProperty('--sidebar-width', w + 'px');
        }
    }

    let dragging = false;

    function onPointerDown(e) {
        dragging = true;
        handle.classList.add('active');
        handle.setPointerCapture(e.pointerId);
        document.body.style.cursor = 'col-resize';
        document.body.style.userSelect = 'none';
        e.preventDefault();
    }

    function onPointerMove(e) {
        if (!dragging) return;
        const maxWidth = Math.floor(window.innerWidth * 0.5);
        let newWidth = window.innerWidth - e.clientX;
        newWidth = Math.max(SIDEBAR_MIN, Math.min(maxWidth, newWidth));
        app.style.setProperty('--sidebar-width', newWidth + 'px');
    }

    function onPointerUp() {
        if (!dragging) return;
        dragging = false;
        handle.classList.remove('active');
        document.body.style.cursor = '';
        document.body.style.userSelect = '';

        // Persist
        const current = getComputedStyle(app).getPropertyValue('--sidebar-width').trim();
        localStorage.setItem(SIDEBAR_STORAGE_KEY, parseInt(current, 10));
    }

    handle.addEventListener('pointerdown', onPointerDown);
    document.addEventListener('pointermove', onPointerMove);
    document.addEventListener('pointerup', onPointerUp);
}

// ---- Chart panel resize handle ----
//
// The handle between the 3D scene and the chart panel sets the height of the WHOLE panel.  One chart group
// shown: --chart-panel-height ('jugglebot-chart-height').  IMU and ODrive groups both shown: its own total,
// --chart-panel-both-height ('jugglebot-chart-height-both'); the IMU/ODrive divider (imu-charts.js) only splits
// that fixed space.  The height model's pure parts are in imu-charts-core.js.

const CHART_HEIGHT_STORAGE_KEY = 'jugglebot-chart-height';
// Retired: the handle's "Charts" label used to collapse the panel and persist 'true' here, which could leave
// the panel stuck at height 0.  The flag is ignored and removed at startup.
const CHART_COLLAPSED_STORAGE_KEY_RETIRED = 'jugglebot-chart-collapsed';

function chartsBothShown(panel) {
    return panel.classList.contains('imu-shown') && !panel.classList.contains('charts-hidden');
}

function initChartResizeHandle() {
    const handle = document.getElementById('chart-resize-handle');
    const panel = document.getElementById('chart-panel');
    const app = document.getElementById('app');
    if (!handle || !panel || !app) return;

    try { localStorage.removeItem(CHART_COLLAPSED_STORAGE_KEY_RETIRED); } catch { /* storage blocked */ }

    let dragging = false;   // drag-to-resize state (declared first: the resize listener below reads it)

    // Stored heights are kept as saved; the APPLIED height is re-clamped to the current window (a height stored on
    // a tall monitor must not leave the 3D view under its minimum or the panel taller than the window).
    let storedSingle = NaN, storedBoth = NaN;
    try {
        storedSingle = parseInt(localStorage.getItem(CHART_HEIGHT_STORAGE_KEY), 10);
        storedBoth = parseInt(localStorage.getItem(imuCore.CHART_BOTH_KEY), 10);
    } catch { /* storage blocked */ }

    function boundsFor(both) {
        const toolbar = document.getElementById('chart-toolbar');
        const divider = document.getElementById('imu-chart-divider');
        const viewer = document.getElementById('viewer-pane');
        return imuCore.panelHeightBounds({
            both,
            toolbarH: toolbar ? toolbar.offsetHeight : 0,
            dividerH: divider ? divider.offsetHeight : 0,
            borderH: panel.offsetHeight - panel.clientHeight,
            viewerTop: viewer ? viewer.getBoundingClientRect().top : 0,
            handleH: handle.offsetHeight,
            windowH: window.innerHeight,
        });
    }

    function applyStoredHeights() {
        // Not while dragging (the drag owns the variable) and not for the mode that has no stored value.
        const s = imuCore.appliedStoredHeight(storedSingle, imuCore.CHART_SINGLE_MIN, boundsFor(false));
        if (Number.isFinite(s)) app.style.setProperty('--chart-panel-height', s + 'px');
        const b = imuCore.appliedStoredHeight(storedBoth, 2 * imuCore.GROUP_MIN_PX + 60, boundsFor(true));
        if (Number.isFinite(b)) app.style.setProperty('--chart-panel-both-height', b + 'px');
        imuChartsRelayout();
    }
    applyStoredHeights();
    window.addEventListener('resize', () => { if (!dragging) applyStoredHeights(); });

    handle.addEventListener('pointerdown', (e) => {
        dragging = true;
        handle.classList.add('active');
        handle.setPointerCapture(e.pointerId);
        document.body.style.cursor = 'row-resize';
        document.body.style.userSelect = 'none';
        e.preventDefault();
    });

    document.addEventListener('pointermove', (e) => {
        if (!dragging) return;
        // With the IMU group shown, the drag only resizes the panel: a hidden ODrive grid stays hidden (the IMU
        // group takes the space).  Only when neither group is visible does the drag re-reveal the ODrive grid
        // (updates its button label + localStorage + rebuilds), so there is something to size.
        if (!panel.classList.contains('imu-shown')) clearChartGridHidden();
        const both = chartsBothShown(panel);
        const bounds = boundsFor(both);
        const h = imuCore.clampPanelHeight(window.innerHeight - e.clientY, bounds);
        if (!Number.isFinite(h)) return;
        app.style.setProperty(both ? '--chart-panel-both-height' : '--chart-panel-height', h + 'px');
        imuChartsRelayout();     // the IMU share follows the new total (clamped; the wanted share is kept)
    });

    document.addEventListener('pointerup', () => {
        if (!dragging) return;
        dragging = false;
        handle.classList.remove('active');
        document.body.style.cursor = '';
        document.body.style.userSelect = '';
        const both = chartsBothShown(panel);
        const current = getComputedStyle(app).getPropertyValue(both ? '--chart-panel-both-height' : '--chart-panel-height').trim();
        const px = parseInt(current, 10);
        if (Number.isFinite(px)) {
            if (both) storedBoth = px; else storedSingle = px;
            try { localStorage.setItem(both ? imuCore.CHART_BOTH_KEY : CHART_HEIGHT_STORAGE_KEY, px); } catch { /* storage blocked */ }
        }
    });
}

// ---- Font size control ----

const FONT_SIZE_STORAGE_KEY = 'jugglebot-font-size';
const FONT_SIZE_MIN = 10;
const FONT_SIZE_MAX = 22;
const FONT_SIZE_STEP = 1;
const FONT_SIZE_DEFAULT = 14;

function initFontSize() {
    const saved = localStorage.getItem(FONT_SIZE_STORAGE_KEY);
    const size = saved ? parseInt(saved, 10) : FONT_SIZE_DEFAULT;
    applyFontSize(size);

    const decreaseBtn = document.getElementById('font-decrease');
    const increaseBtn = document.getElementById('font-increase');
    if (decreaseBtn) {
        decreaseBtn.addEventListener('click', () => {
            const current = getCurrentFontSize();
            if (current > FONT_SIZE_MIN) applyFontSize(current - FONT_SIZE_STEP);
        });
    }
    if (increaseBtn) {
        increaseBtn.addEventListener('click', () => {
            const current = getCurrentFontSize();
            if (current < FONT_SIZE_MAX) applyFontSize(current + FONT_SIZE_STEP);
        });
    }
}

function getCurrentFontSize() {
    return parseInt(document.documentElement.style.fontSize, 10) || FONT_SIZE_DEFAULT;
}

function applyFontSize(size) {
    size = Math.max(FONT_SIZE_MIN, Math.min(FONT_SIZE_MAX, size));
    document.documentElement.style.fontSize = size + 'px';
    localStorage.setItem(FONT_SIZE_STORAGE_KEY, size);
    const label = document.getElementById('font-size-label');
    if (label) label.textContent = size + 'px';
}

// ---- Topic discovery ----

/**
 * Topics we subscribe to for data processing (not just monitoring).
 *
 * CONTRACT: this set must equal the topic-name literals passed to every
 * ros.subscribe(...) call across ros_ws/gui/js/*.js. runTopicDiscovery() below
 * gives every OTHER discovered topic a raw ros.subscribeSpy() (cbor-raw,
 * ros-bridge.js) purely to count arrivals; rosbridge fixes a topic's
 * subscription as raw-vs-decoded at first creation and shares it across every
 * subscriber, so a spy landing on a topic this GUI also subscribes decoded
 * would break whichever subscription lost that race. Keeping this set exactly
 * in sync with the real subscribe() calls is what keeps the two paths from
 * ever sharing a topic. tests/ros/test_rosbridge_websocket_lean.py pins it.
 */
const GUI_SUBSCRIBED_TOPICS = new Set([
    'robot_state', 'bb/heartbeat', 'orchestrator_state',
    'profile', 'link_status', 'udp_diag', 'clock_diag', 'hand_telemetry',
    'gui/mocap_data', 'balls',
    'gui/rigid_body_poses',
    'robot_frame', 'mocap/status', 'hand_fan/status', 'platform_imu/status',
    'leg_setpoint_echo', 'control_mode_topic', 'motion/diagnostics',
    'bb/calibration_result', 'bb/calibration_attempt', 'cone/heartbeat', 'cone/timing_result',
    'skills/attempt', 'camera/heartbeat', 'camera/auto_record', 'rosout',
]);

/** Active spy subscriptions: Map<topicName, ROSLIB.Topic> */
const spySubscriptions = new Map();
let discoveryTimer = null;

function startTopicDiscovery() {
    // Run immediately, then every 3 seconds
    runTopicDiscovery();
    if (!discoveryTimer) {
        discoveryTimer = setInterval(runTopicDiscovery, 3000);
    }
}

function stopTopicDiscovery() {
    if (discoveryTimer) {
        clearInterval(discoveryTimer);
        discoveryTimer = null;
    }
    // Clean up spy subscriptions
    for (const topic of spySubscriptions.values()) {
        ros.unsubscribeSpy(topic);
    }
    spySubscriptions.clear();
}

function runTopicDiscovery() {
    ros.discoverTopics((result) => {
        if (!result || !result.topics) return;

        const topics = result.topics;
        const types = result.types || [];

        for (let i = 0; i < topics.length; i++) {
            const name = topics[i].startsWith('/') ? topics[i].substring(1) : topics[i];
            const type = types[i] || '';

            // Register for display
            registerTopic(name, type);

            // Skip topics we already have full subscriptions for
            if (GUI_SUBSCRIBED_TOPICS.has(name)) continue;

            // The 300 Hz mocap-stream topics are never spied (BUG-21 option 1): their rows
            // show mocap_node's reported rate. Registered above for display only.
            if (REPORTED_TOPICS.has(name)) continue;

            // Skip if we already have a spy subscription
            if (spySubscriptions.has(name)) continue;

            // Create a lightweight spy subscription
            const spyTopic = ros.subscribeSpy(name, type, () => {
                recordTopicMessage(name);
            }, 200);

            if (spyTopic) {
                spySubscriptions.set(name, spyTopic);
            }
        }
    });
}

// ---- Start ----

// Wait for ROSLIB to be available (loaded via script tag in HTML)
if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
} else {
    init();
}
