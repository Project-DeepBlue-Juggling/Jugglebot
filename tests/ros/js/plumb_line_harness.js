// plumb_line_harness.js — the REAL ros_ws/gui/js/plumb-line-model.js under node. Prints one JSON object.
import {
    parsePlumbStatus, plumbScene, tiltMrad, leanDirection, stateStyle,
    LEAN_GAIN, RING_MRAD, GRAVITY_MMPS2, DEFAULT_ANCHOR_MM, DEFAULT_LENGTH_MM, MEASURED_COLOUR,
} from './plumb-line-model.js';

function status(kv) {
    return { values: Object.entries(kv).map(([key, value]) => ({ key, value })) };
}
const base = {
    qtm_receiving: '1',
    plumb_line_state: 'NOT_SEEN', plumb_line_gx_mmps2: '43.00', plumb_line_gy_mmps2: '83.00',
    plumb_line_measured_gx: '', plumb_line_measured_gy: '', plumb_line_tilt_mrad: '',
    plumb_line_delta_mrad: '', plumb_line_length_mm: '', plumb_line_swing_mm: '',
    plumb_line_reason: '', plumb_line_age_s: '', plumb_line_suspension_mm: '', plumb_line_tip_mm: '',
};
const pending = {
    ...base, plumb_line_state: 'PENDING',
    plumb_line_measured_gx: '14.20', plumb_line_measured_gy: '19.80',
    plumb_line_length_mm: '1588.2', plumb_line_swing_mm: '0.55',
    plumb_line_suspension_mm: '-729.9,214.0,2288.5', plumb_line_tip_mm: '-727.6,217.2,700.3',
};
const adopted = {
    ...pending, plumb_line_state: 'ADOPTED',
    plumb_line_gx_mmps2: '14.20', plumb_line_gy_mmps2: '19.80',
};

console.log(JSON.stringify({
    constants: { LEAN_GAIN, RING_MRAD, GRAVITY_MMPS2, DEFAULT_ANCHOR_MM, DEFAULT_LENGTH_MM, MEASURED_COLOUR },
    noPlumbKeys: parsePlumbStatus(status({ qtm_receiving: '1' })),
    nullMsg: parsePlumbStatus(null),
    sceneOfNull: plumbScene(null),
    parsedNotSeen: parsePlumbStatus(status(base)),
    parsedPending: parsePlumbStatus(status(pending)),
    garbagePosition: parsePlumbStatus(status({ ...pending, plumb_line_tip_mm: '1,2', plumb_line_suspension_mm: 'a,b,c' })),
    tiltConfig: tiltMrad({ gx: 43, gy: 83 }),
    dirZero: leanDirection({ gx: 0, gy: 0 }),
    dirConfig: leanDirection({ gx: 43, gy: 83 }),
    dirConfigGain1: leanDirection({ gx: 43, gy: 83 }, 1),
    notSeen: plumbScene(parsePlumbStatus(status(base))),
    pending: plumbScene(parsePlumbStatus(status(pending))),
    adopted: plumbScene(parsePlumbStatus(status(adopted))),
    styles: Object.fromEntries(['ADOPTED', 'PENDING', 'DRIFTED', 'REFUSED', 'NOT_SEEN', 'DISABLED', 'WHAT', '']
        .map((s) => [s, stateStyle(s)])),
}));
