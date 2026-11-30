/**
 * plumb-line.js — the Plumb Line layer of the 3D viewer (View menu: Plumb Line).
 *
 * Draws what plumb-line-model.js's plumbScene() returns, in the Mocap frame
 * (the scene's world):
 *   - the real string and its weight, where the Mocap sees them;
 *   - a dashed true-vertical line (Mocap -z) from the suspension point to the floor;
 *   - a big arrow along the gravity vector the Tracker's Fit uses, its lean
 *     exaggerated (LEAN_GAIN) and coloured by the plumb line's state;
 *   - a second, lighter arrow when the line measures a different vector
 *     (PENDING or DRIFTED), so the change waiting for acceptance is visible;
 *   - a floor ring and a spoke under the suspension point: where the arrow
 *     lands, against RING_MRAD of lean;
 *   - a label with the numbers.
 *
 * Fed from mocap/status (5 Hz), live and in replay alike.
 */

import * as THREE from 'three';
import { scene, sceneGroups, robotToThreeScaled } from './viewer.js';
import { parsePlumbStatus, plumbScene, VERTICAL_COLOUR } from './plumb-line-model.js';

const MM = 0.001;                 // mm -> scene units (m)
const SHAFT_RADIUS = 0.007;
const HEAD_RADIUS = 0.028;
const HEAD_LENGTH = 0.09;
const ARROW_FRACTION = 0.9;       // of the line length, so the head stays clear of the floor ring
const UP = new THREE.Vector3(0, 1, 0);

let group = null;        // the View-menu toggle (sceneGroups['Plumb Line'])
let content = null;      // everything drawn; hidden until a status with plumb values arrives
let stringLine, verticalLine, ring, spoke, bob, label;
let arrowInForce, arrowMeasured;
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

/** A unit-length arrow along -Y (shaft then head), scaled and turned per update. */
function makeArrow(opacity) {
    const mat = new THREE.MeshStandardMaterial({
        color: 0xffffff, emissive: 0xffffff, emissiveIntensity: 0.35,
        transparent: true, opacity, depthWrite: opacity >= 1,
    });
    const g = new THREE.Group();
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 16), mat);
    const head = new THREE.Mesh(new THREE.ConeGeometry(1, 1, 24), mat);
    head.rotation.x = Math.PI;          // cone points along -Y
    g.add(shaft, head);
    g.userData = { shaft, head, mat };
    return g;
}

function setArrow(arrow, from, dir, length, colour, thickness) {
    const { shaft, head, mat } = arrow.userData;
    mat.color.set(colour);
    mat.emissive.set(colour);
    const headLen = Math.min(HEAD_LENGTH, length * 0.3);
    const shaftLen = length - headLen;
    shaft.scale.set(SHAFT_RADIUS * thickness, shaftLen, SHAFT_RADIUS * thickness);
    shaft.position.set(0, -shaftLen / 2, 0);
    head.scale.set(HEAD_RADIUS * thickness, headLen, HEAD_RADIUS * thickness);
    head.position.set(0, -shaftLen - headLen / 2, 0);
    arrow.position.copy(from);
    arrow.quaternion.setFromUnitVectors(UP.clone().negate(), dir);
    arrow.visible = true;
}

function drawLabel(lines, colour) {
    const key = colour + '|' + lines.join('|');
    if (key === labelKey) return;
    labelKey = key;
    const ctx = labelCanvas.getContext('2d');
    const w = labelCanvas.width, h = labelCanvas.height;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = 'rgba(15, 23, 42, 0.78)';
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = colour;
    ctx.fillRect(0, 0, 10, h);
    ctx.textBaseline = 'middle';
    const row = h / (lines.length + 0.4);
    lines.forEach((text, i) => {
        ctx.font = (i === 0 ? '600 ' : '') + '36px ui-monospace, Menlo, Consolas, monospace';
        ctx.fillStyle = i === 0 ? '#f8fafc' : '#cbd5e1';
        ctx.fillText(text, 26, row * (i + 0.7));
    });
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
    spoke = makeLine(0xffffff, false);
    arrowInForce = makeArrow(0.9);
    arrowMeasured = makeArrow(0.45);

    bob = new THREE.Mesh(
        new THREE.ConeGeometry(0.018, 0.07, 16),
        new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.6, roughness: 0.35 }));
    bob.rotation.x = Math.PI;           // point down

    ring = new THREE.Mesh(
        new THREE.RingGeometry(0.985, 1.0, 64),
        new THREE.MeshBasicMaterial({ color: VERTICAL_COLOUR, side: THREE.DoubleSide, transparent: true, opacity: 0.7 }));
    ring.rotation.x = -Math.PI / 2;     // flat on the floor (Three Y-up)

    labelCanvas = document.createElement('canvas');
    labelCanvas.width = 880;
    labelCanvas.height = 250;
    labelTexture = new THREE.CanvasTexture(labelCanvas);
    label = new THREE.Sprite(new THREE.SpriteMaterial({ map: labelTexture, transparent: true, depthTest: false }));
    label.scale.set(0.9, 0.9 * labelCanvas.height / labelCanvas.width, 1);
    label.renderOrder = 20;

    content.add(verticalLine, stringLine, spoke, arrowInForce, arrowMeasured, bob, ring, label);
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

    const length = model.lengthMm * MM * ARROW_FRACTION;
    let landing = null;
    if (model.inForce) {
        const dir = dirToThree(model.inForce.dir);
        setArrow(arrowInForce, top, dir, length, model.inForce.colour, 1.0);
        // Where the arrow's line meets the floor: the spoke from the ring's centre.
        landing = top.clone().addScaledVector(dir, top.y / -dir.y);
    } else {
        arrowInForce.visible = false;
    }
    if (model.measured) {
        setArrow(arrowMeasured, top, dirToThree(model.measured.dir), length, model.measured.colour, 0.8);
    } else {
        arrowMeasured.visible = false;
    }

    ring.position.set(floor.x, floor.y + 0.002, floor.z);
    ring.scale.setScalar(model.ringRadiusMm * MM);
    spoke.visible = !!landing;
    if (landing) {
        landing.y = floor.y + 0.002;
        spoke.material.color.set(model.colour);
        setLine(spoke, new THREE.Vector3(floor.x, floor.y + 0.002, floor.z), landing);
    }

    drawLabel(model.lines, model.colour);
    label.position.set(top.x, top.y + 0.22, top.z);

    content.visible = true;
}

/** Disconnect / replay seek: forget the picture (the View-menu choice is untouched). */
export function plumbLineReset() {
    if (content) content.visible = false;
}
