"""The ``mocap/status`` contract — one definition of "QTM is ready" (F4/Q1-Q3).

``mocap_node`` publishes a DiagnosticStatus on ``mocap/status`` at 5 Hz; two
consumers gate BB calibration on it:

* ``teensy_bridge_node._svc_bb_calibrate`` — refuses the service call, so a
  manual Calibrate press with QTM dark never dispatches an RPC;
* ``orchestrator_node._qtm_ready`` — the Ball Butler auto-calibration
  (``jugglebot.bb_auto_calibrate``) WAITS instead of calling the service, so
  an unattended trigger never collects a refusal it could have predicted.

WHY THIS MODULE EXISTS RATHER THAN A ``_qtm_ready`` IN EACH NODE. The two
consumers must answer the same question the same way. If they drift — one
node's marker floor raised, the other's not — the failure is silent and
directional: the auto-calibration would wait while the GUI button still
dispatched (or the reverse, the trigger firing into a bridge that always
refuses and burning its retries). Both nodes keep their own ``_qtm_ready()``
method — the cached snapshot and its age are per-node state — but the
PREDICATE and the two thresholds live here, once.

Pure Python: no ROS imports, so ``motion/``-style test access is free and the
module can be imported from anywhere in the tree.
"""

from __future__ import annotations

from typing import Any, Iterable, Optional, Tuple

from jugglebot.bb_calibration import BB_MARKER_COUNT, BB_YAW_ANCHOR_INDEX

#: Topic the status is published on — documentation and test reference ONLY.
#: The three call sites (mocap_node's create_publisher, the bridge's and the
#: orchestrator's create_subscription) spell the string out as a LITERAL on
#: purpose: tools/gen_choreography_map.py resolves endpoint names by AST and
#: refuses, by its honesty rule, to follow an attribute expression, so a
#: constant at the call site would erase the wire from
#: ros_ws/docs/choreography.md. That generated map — pinned by
#: tests/ros/test_choreography_map.py — is what actually keeps the publisher
#: and its two subscribers spelling the same topic.
MOCAP_STATUS_TOPIC = 'mocap/status'

#: KeyValue keys. Named here so a typo in a consumer is a NameError at import
#: rather than a silently-missing key that reads as "not ready" forever.
KEY_QTM_RECEIVING = 'qtm_receiving'
KEY_BB_MARKERS_VISIBLE = 'bb_markers_visible'
#: Historical name: since the 2026-09-27 relabelling this flag reports the
#: yaw-ANCHOR marker (``bb_calibration.BB_YAW_ANCHOR_INDEX``, QTM 4), not QTM 3.
#: The key string is kept so recorded bags and consumers stay readable.
KEY_MARKER3_VISIBLE = 'marker3_visible'
KEY_ALIGNED = 'aligned'
KEY_QTM_SYNCED = 'qtm_synced'
#: Robot frame (robot_frame.py): ``aligned`` above is now "the robot frame is
#: known" (the last fit was OK). These say how well, and why not.
KEY_ROBOT_FRAME_OK = 'robot_frame_ok'
KEY_ROBOT_FRAME_RMS_MM = 'robot_frame_rms_mm'
KEY_ROBOT_FRAME_N_MATCHED = 'robot_frame_n_matched'
KEY_ROBOT_FRAME_AGE_S = 'robot_frame_age_s'
KEY_ROBOT_FRAME_REASON = 'robot_frame_reason'
KEY_ROBOT_FRAME_SETTLED = 'robot_frame_settled'
KEY_ROBOT_FRAME_MOVE_COUNT = 'robot_frame_move_count'
KEY_ROBOT_FRAME_LAST_MOVE_MM = 'robot_frame_last_move_mm'
KEY_ROBOT_FRAME_LAST_MOVE_DEG = 'robot_frame_last_move_deg'
KEY_ROBOT_FRAME_LAST_MOVE_S = 'robot_frame_last_move_s'
KEY_ROBOT_FRAME_ORIGIN_MM = 'robot_frame_origin_mm'
KEY_ROBOT_FRAME_YAW_DEG = 'robot_frame_yaw_deg'
#: Plumb line (plumb_line_monitor.py): informational ONLY. ``evaluate`` below
#: reads none of these and the status level never depends on them: the plumb
#: line never blocks a skill (tests/ros/test_mocap_node_plumb_line.py).
#: ``plumb_line_state`` is DISABLED / NOT_SEEN / REFUSED / PENDING / ADOPTED /
#: DRIFTED; gx/gy are the vector IN FORCE, measured_gx/gy the latest
#: quality-passing measurement (empty until one exists).
KEY_PLUMB_LINE_STATE = 'plumb_line_state'
KEY_PLUMB_LINE_GX = 'plumb_line_gx_mmps2'
KEY_PLUMB_LINE_GY = 'plumb_line_gy_mmps2'
KEY_PLUMB_LINE_MEASURED_GX = 'plumb_line_measured_gx'
KEY_PLUMB_LINE_MEASURED_GY = 'plumb_line_measured_gy'
KEY_PLUMB_LINE_TILT_MRAD = 'plumb_line_tilt_mrad'
KEY_PLUMB_LINE_DELTA_MRAD = 'plumb_line_delta_mrad'
KEY_PLUMB_LINE_LENGTH_MM = 'plumb_line_length_mm'
KEY_PLUMB_LINE_SWING_MM = 'plumb_line_swing_mm'
KEY_PLUMB_LINE_REASON = 'plumb_line_reason'
KEY_PLUMB_LINE_AGE_S = 'plumb_line_age_s'
#: Where the line is, for the GUI's 3D scene: 'x,y,z' mm in the Mocap frame of
#: the suspension point and of the mean tip marker, from the latest window that
#: produced numbers (empty until one has).
KEY_PLUMB_LINE_SUSPENSION_MM = 'plumb_line_suspension_mm'
KEY_PLUMB_LINE_TIP_MM = 'plumb_line_tip_mm'

#: A ``mocap/status`` sample older than this counts as no signal at all. The
#: publisher runs at 5 Hz, so 1.0 s is five consecutive missed cycles — far
#: beyond executor jitter (a loaded box cannot manufacture a refusal) yet fast
#: enough that a dead mocap_node is caught before the sweep is commanded.
MOCAP_STATUS_MAX_AGE_S = 1.0

#: BB fiducials that must be visible. ``bb_calibration.find_rotation_axis``
#: needs >= 2 markers to average an axis; 3 is one marker of margin against a
#: single occlusion mid-sweep turning a valid calibration into a wasted one.
MIN_BB_MARKERS_VISIBLE = 3

#: Refusal codes. TWO of them, because they send the operator to different
#: subsystems (the toss-ladder doctrine, ``toss_sequencer._step_checking``):
#: QTM_STALE is "nothing in ROS knows what QTM is doing" — the QTM machine or
#: mocap_node. BB_MARKERS_NOT_VISIBLE is "QTM streams fine but cannot resolve
#: the BB constellation" — occlusion or marker placement at the robot.
#: Collapsing them into one code would be the cheaper implementation and the
#: more expensive bench session.
CODE_QTM_STALE = 'QTM_STALE'
CODE_BB_MARKERS_NOT_VISIBLE = 'BB_MARKERS_NOT_VISIBLE'


def decode_status(values: Iterable[Any]) -> dict:
    """DiagnosticStatus ``values`` (KeyValue pairs) → a plain ``{key: value}``."""
    return {kv.key: kv.value for kv in values}


def evaluate(kv: Optional[dict], age_s: float) -> Tuple[bool, str, str]:
    """Is QTM in a state where a BB calibration sweep can produce data?

    Args:
        kv:     the decoded KeyValues of the most recent ``mocap/status``, or
                ``None`` if none has ever arrived.
        age_s:  seconds since that message arrived (ignored when ``kv`` is None).

    Returns:
        ``(ready, code, detail)``. ``code``/``detail`` are empty on success.

    Fails CLOSED: no status, an unparseable count, or a status that says QTM is
    dark all refuse. The alternative — assume ready when unsure — commands a
    physical sweep that at best produces nothing and at worst produces a
    fittable fragment of garbage that ``ball_butler_node`` then aims every
    throw with.
    """
    if kv is None:
        return (False, CODE_QTM_STALE,
                'no mocap/status has ever been received — is mocap_node running?')

    if age_s > MOCAP_STATUS_MAX_AGE_S:
        return (False, CODE_QTM_STALE,
                f'no mocap status for {age_s:.1f} s '
                f'(limit {MOCAP_STATUS_MAX_AGE_S:.1f} s)')

    if kv.get(KEY_QTM_RECEIVING, '0') != '1':
        return (False, CODE_QTM_STALE,
                'mocap_node reports no QTM packets arriving')

    try:
        visible = int(kv.get(KEY_BB_MARKERS_VISIBLE, '0'))
    except (TypeError, ValueError):
        visible = 0
    marker3 = kv.get(KEY_MARKER3_VISIBLE, '0') == '1'
    if visible < MIN_BB_MARKERS_VISIBLE or not marker3:
        return (False, CODE_BB_MARKERS_NOT_VISIBLE,
                f'{visible}/{BB_MARKER_COUNT} visible (need >= '
                f'{MIN_BB_MARKERS_VISIBLE} incl. yaw-anchor Marker '
                f'{BB_YAW_ANCHOR_INDEX + 1}, seen={"yes" if marker3 else "no"})')

    return (True, '', '')
