/**
 * plumb-line-model.js — what the 3D scene's Plumb Line layer shows, as plain data.
 *
 * DOM-free and three-free so it runs under node (tests/ros/test_gui_plumb_line.py).
 * plumb-line.js draws what plumbScene() returns.
 *
 * Source: the `plumb_line_*` values of `mocap/status` (mocap_node.py,
 * plumb_line_monitor.py, mocap_status.py; the key strings below are the contract).
 * Everything is in the Mocap frame, mm, which is the scene's world.
 *
 * The real lean of gravity in the Mocap frame is a few mrad, about a hair's width
 * on screen, so the arrows exaggerate it by LEAN_GAIN. The string, when the line
 * is seen, is drawn where it really is.
 */

export const KEY_STATE = 'plumb_line_state';
export const KEY_GX = 'plumb_line_gx_mmps2';
export const KEY_GY = 'plumb_line_gy_mmps2';
export const KEY_MEASURED_GX = 'plumb_line_measured_gx';
export const KEY_MEASURED_GY = 'plumb_line_measured_gy';
export const KEY_LENGTH_MM = 'plumb_line_length_mm';
export const KEY_SWING_MM = 'plumb_line_swing_mm';
export const KEY_REASON = 'plumb_line_reason';
export const KEY_SUSPENSION_MM = 'plumb_line_suspension_mm';
export const KEY_TIP_MM = 'plumb_line_tip_mm';

/** jugglebot/tracking/ballistics.py GRAVITY_MMPS2. */
export const GRAVITY_MMPS2 = 9806.0;

/** The arrows' lean is the real lean times this (4.4 mrad draws as 6.3 deg). */
export const LEAN_GAIN = 25;

/** Where the layer stands until the line has been measured this launch: the
 *  suspension point and line length read from bag 2026-11-29_23-35-21. */
export const DEFAULT_ANCHOR_MM = [-730.0, 214.0, 2288.0];
export const DEFAULT_LENGTH_MM = 1588.0;

/** The floor ring marks this much lean, at the same exaggeration as the arrows. */
export const RING_MRAD = 5.0;

/** Two vectors closer than this draw as one arrow (the adopt band is 1 mrad). */
export const SAME_VECTOR_MRAD = 0.05;

const STATE_STYLE = {
    ADOPTED:  { colour: '#22c55e', text: 'adopted this launch' },
    PENDING:  { colour: '#f59e0b', text: 'awaiting acceptance' },
    DRIFTED:  { colour: '#f59e0b', text: 'moved since adoption' },
    REFUSED:  { colour: '#ef4444', text: 'seen, measurement refused' },
    NOT_SEEN: { colour: '#94a3b8', text: 'line not seen' },
    DISABLED: { colour: '#64748b', text: 'off (no template)' },
};
export const MEASURED_COLOUR = '#38bdf8';
export const VERTICAL_COLOUR = '#94a3b8';

export function stateStyle(state) {
    return STATE_STYLE[state] || { colour: '#94a3b8', text: state || 'no status' };
}

function num(s) {
    if (s === undefined || s === null || s === '') return NaN;
    const v = Number(s);
    return Number.isFinite(v) ? v : NaN;
}

function xyz(s) {
    if (typeof s !== 'string' || s === '') return null;
    const parts = s.split(',').map(Number);
    return (parts.length === 3 && parts.every(Number.isFinite)) ? parts : null;
}

function vec(gx, gy) {
    return (Number.isFinite(gx) && Number.isFinite(gy)) ? { gx, gy } : null;
}

/** The plumb values of one mocap/status message, or null when it carries none
 *  (an older bag, or a node without the plumb line). */
export function parsePlumbStatus(msg) {
    const kv = {};
    for (const v of ((msg && msg.values) || [])) kv[v.key] = v.value;
    if (!(KEY_STATE in kv)) return null;
    return {
        state: String(kv[KEY_STATE]),
        inForce: vec(num(kv[KEY_GX]), num(kv[KEY_GY])),
        measured: vec(num(kv[KEY_MEASURED_GX]), num(kv[KEY_MEASURED_GY])),
        lengthMm: num(kv[KEY_LENGTH_MM]),
        swingMm: num(kv[KEY_SWING_MM]),
        reason: String(kv[KEY_REASON] || ''),
        suspension: xyz(kv[KEY_SUSPENSION_MM]),
        tip: xyz(kv[KEY_TIP_MM]),
    };
}

/** Lean of a gravity vector in mrad: x, y and the total angle from vertical. */
export function tiltMrad(v) {
    const x = 1000 * v.gx / GRAVITY_MMPS2;
    const y = 1000 * v.gy / GRAVITY_MMPS2;
    return { x, y, total: Math.hypot(x, y) };
}

/** Unit vector, Mocap frame, pointing down along gravity with the lean times `gain`. */
export function leanDirection(v, gain = LEAN_GAIN) {
    const x = gain * v.gx / GRAVITY_MMPS2;
    const y = gain * v.gy / GRAVITY_MMPS2;
    const n = Math.hypot(x, y, 1);
    return [x / n, y / n, -1 / n];
}

function fmt(v) { return (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1); }

function tiltText(v) {
    const t = tiltMrad(v);
    return `x ${fmt(t.x)}  y ${fmt(t.y)} mrad`;
}

/**
 * Everything the layer draws, from the latest parsed status (null = none yet).
 *
 *   anchor        [x,y,z] mm, the suspension point (measured, else the default)
 *   lengthMm      suspension to tip (measured, else the default)
 *   string        { from, to } the real line, only while it has been measured
 *   inForce       { dir, colour } the big arrow: the vector the Tracker's Fit uses
 *   measured      { dir, colour } a second arrow, only when the line measures
 *                 something other than the vector in force
 *   ringRadiusMm  floor ring: RING_MRAD of lean at the arrows' exaggeration
 *   lines         label text, top to bottom
 */
export function plumbScene(status) {
    if (!status) return null;
    const seen = !!(status.suspension && status.tip);
    const anchor = seen ? status.suspension : DEFAULT_ANCHOR_MM;
    const lengthMm = (seen && Number.isFinite(status.lengthMm) && status.lengthMm > 0)
        ? status.lengthMm : DEFAULT_LENGTH_MM;
    const style = stateStyle(status.state);
    const out = {
        anchor, lengthMm, seen,
        string: seen ? { from: status.suspension, to: status.tip } : null,
        inForce: null, measured: null,
        ringRadiusMm: anchor[2] * LEAN_GAIN * RING_MRAD / 1000,
        colour: style.colour,
        lines: [`Plumb line: ${style.text}`],
    };
    if (status.inForce) {
        out.inForce = { dir: leanDirection(status.inForce), colour: style.colour };
        out.lines.push(`in force  ${tiltText(status.inForce)}`);
    }
    if (status.measured) {
        const d = status.inForce
            ? 1000 * Math.hypot(status.measured.gx - status.inForce.gx,
                                status.measured.gy - status.inForce.gy) / GRAVITY_MMPS2
            : Infinity;
        if (d > SAME_VECTOR_MRAD) {
            out.measured = { dir: leanDirection(status.measured), colour: MEASURED_COLOUR };
            out.lines.push(`measured  ${tiltText(status.measured)}`);
        }
    }
    if (seen) {
        const swing = Number.isFinite(status.swingMm) ? `, swing ${status.swingMm.toFixed(1)} mm` : '';
        out.lines.push(`line ${(lengthMm / 1000).toFixed(2)} m${swing}`);
    }
    out.lines.push(`lean drawn ×${LEAN_GAIN}; ring = ${RING_MRAD} mrad`);
    return out;
}
