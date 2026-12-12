/**
 * plumb-line.js — the Plumb Line layer of the 3D viewer (View menu: Plumb Line).
 *
 * Draws what plumb-line-model.js's plumbScene() returns, in the Mocap frame
 * (the scene's world):
 *   - the real string and its weight, where the Mocap sees them;
 *   - a dashed line along Mocap -z (the reference of the label's numbers) from
 *     the suspension point to the floor;
 *   - a line along the gravity vector held for the Tracker's Fit, coloured by the
 *     plumb line's state, and a second one when the plumb line measures a
 *     different vector (PENDING or DRIFTED); all at true scale;
 *   - a placard with the numbers (plumb-line-label.js).
 *
 * Fed from mocap/status (5 Hz), live and in replay alike.
 */

import * as THREE from 'three';
import { scene, sceneGroups, robotToThreeScaled } from './viewer.js';
import { parsePlumbStatus, plumbScene, VERTICAL_COLOUR, MEASURED_COLOUR } from './plumb-line-model.js';
import { drawPlacard, PLACARD_W, PLACARD_H } from './plumb-line-label.js';

const MM = 0.001;                 // mm -> scene units (m)
const LABEL_WIDTH = 1.2;          // placard width in the scene, m
let group = null;        // the View-menu toggle (sceneGroups['Plumb Line'])
let content = null;      // everything drawn; hidden until a status with plumb values arrives
let stringLine, verticalLine, bob, label;
let inForceLine, measuredLine;
let labelCanvas, labelTexture, labelKey = '';

function toThree(p) { return robotToThreeScaled(p[0], p[1], p[2]); }

/** Direction (Mocap frame) -> Three (x, z, -y), as robotToThree. */
function dirToThree(d) { return new THREE.Vector3(d[0], d[2], -d[1]).normalize(); }

function makeLine(colour, dashed) {
    const geom = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, -1, 0)]);
    const mat = dashed
        ? new THREE.LineDashedMaterial({ color: colour, dashSize: 0.04, gapSize: 0.03, transparent: true, opacity: 0.8 })
        : new THREE.LineBasicMaterial({ color: colour });
    const line = new THREE.Line(geom, mat);
    line.frustumCulled = false;
    return line;
}

function setLine(line, a, b) {
    const pos = line.geometry.attributes.position;
    pos.setXYZ(0, a.x, a.y, a.z);
    pos.setXYZ(1, b.x, b.y, b.z);
    pos.needsUpdate = true;
    if (line.material.isLineDashedMaterial) line.computeLineDistances();
}

/** A lean line of the line's length from the suspension point, or hidden. */
function setLean(line, from, lean, length) {
    line.visible = !!lean;
    if (!lean) return;
    line.material.color.set(lean.colour);
    setLine(line, from, from.clone().addScaledVector(dirToThree(lean.dir), length));
}

function drawLabel(placard) {
    const key = JSON.stringify(placard);
    if (key === labelKey) return;
    labelKey = key;
    drawPlacard(labelCanvas.getContext('2d'), placard);
    labelTexture.needsUpdate = true;
}

export function initPlumbLine() {
    group = new THREE.Group();
    group.name = 'plumb-line';
    content = new THREE.Group();
    content.visible = false;
    group.add(content);
    scene.add(group);
    sceneGroups['Plumb Line'] = group;

    verticalLine = makeLine(VERTICAL_COLOUR, true);
    stringLine = makeLine(0xf8fafc, false);
    inForceLine = makeLine(0xffffff, false);
    measuredLine = makeLine(MEASURED_COLOUR, false);

    bob = new THREE.Mesh(
        new THREE.ConeGeometry(0.018, 0.07, 16),
        new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.6, roughness: 0.35 }));
    bob.rotation.x = Math.PI;           // point down

    labelCanvas = document.createElement('canvas');
    labelCanvas.width = PLACARD_W;
    labelCanvas.height = PLACARD_H;
    labelTexture = new THREE.CanvasTexture(labelCanvas);
    label = new THREE.Sprite(new THREE.SpriteMaterial({ map: labelTexture, transparent: true, depthTest: false }));
    label.scale.set(LABEL_WIDTH, LABEL_WIDTH * PLACARD_H / PLACARD_W, 1);
    label.renderOrder = 20;

    content.add(verticalLine, stringLine, inForceLine, measuredLine, bob, label);
}

/** mocap/status handler (live and replay). */
export function plumbLineOnMocapStatus(msg) {
    if (!group) return;
    const model = plumbScene(parsePlumbStatus(msg));
    if (!model) return;
    const top = toThree(model.anchor);
    const floor = toThree([model.anchor[0], model.anchor[1], 0]);
    setLine(verticalLine, top, floor);

    if (model.string) {
        const tip = toThree(model.string.to);
        setLine(stringLine, toThree(model.string.from), tip);
        bob.position.copy(tip);
    }
    stringLine.visible = bob.visible = !!model.string;

    setLean(inForceLine, top, model.inForce, model.lengthMm * MM);
    setLean(measuredLine, top, model.measured, model.lengthMm * MM);

    drawLabel(model.placard);
    label.position.set(top.x, top.y + 0.3, top.z);

    content.visible = true;
}

/** Disconnect / replay seek: forget the picture (the View-menu choice is untouched). */
export function plumbLineReset() {
    if (content) content.visible = false;
}
