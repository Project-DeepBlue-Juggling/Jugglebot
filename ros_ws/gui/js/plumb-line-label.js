/**
 * plumb-line-label.js — paints the Plumb Line placard on a 2D canvas context.
 *
 * DOM-free and three-free: plumb-line.js puts the canvas on a sprite. Numbers
 * come from plumbScene().placard. Left: the lean table. Right: a fixed
 * schematic of the hanging weight (not to scale, it never moves) carrying the
 * measured line length and swing.
 */

export const PLACARD_W = 1180;
export const PLACARD_H = 450;

const MONO = 'ui-monospace, Menlo, Consolas, monospace';
const SANS = 'system-ui, -apple-system, "Segoe UI", sans-serif';
const BRIGHT = '#f8fafc';
const SOFT = '#cbd5e1';
const DIM = '#94a3b8';
const RULE = 'rgba(148, 163, 184, 0.35)';

const DIVIDER_X = 800;
const COL_X = 560;       // right edge of the x column
const COL_Y = 750;       // right edge of the y column

function text(ctx, s, x, y, font, colour, align = 'left') {
    ctx.font = font;
    ctx.fillStyle = colour;
    ctx.textAlign = align;
    ctx.fillText(s, x, y);
}

function line(ctx, x1, y1, x2, y2, colour, width = 3, dash = []) {
    ctx.strokeStyle = colour;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
    ctx.setLineDash([]);
}

/** Filled arrowhead with its point at (x, y), pointing along the unit (dx, dy). */
function head(ctx, x, y, dx, dy, colour) {
    const len = 14, half = 7;
    ctx.fillStyle = colour;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x - len * dx + half * dy, y - len * dy - half * dx);
    ctx.lineTo(x - len * dx - half * dy, y - len * dy + half * dx);
    ctx.closePath();
    ctx.fill();
}

function dimension(ctx, x1, y1, x2, y2) {
    const n = Math.hypot(x2 - x1, y2 - y1);
    const dx = (x2 - x1) / n, dy = (y2 - y1) / n;
    line(ctx, x1, y1, x2, y2, SOFT, 2);
    head(ctx, x2, y2, dx, dy, SOFT);
    head(ctx, x1, y1, -dx, -dy, SOFT);
}

function drawTable(ctx, p) {
    text(ctx, 'PLUMB LINE', 40, 48, `600 30px ${SANS}`, DIM);
    text(ctx, p.title, 40, 96, `600 40px ${SANS}`, p.colour);
    line(ctx, 40, 132, COL_Y, 132, RULE, 2);

    text(ctx, 'Gravity lean from Mocap z', 40, 172, `34px ${SANS}`, BRIGHT);
    text(ctx, 'mm sideways per metre of drop', 40, 212, `28px ${SANS}`, DIM);
    if (!p.rows.length) return;
    text(ctx, 'x', COL_X, 250, `28px ${MONO}`, DIM, 'right');
    text(ctx, 'y', COL_Y, 250, `28px ${MONO}`, DIM, 'right');
    p.rows.forEach((r, i) => {
        const y = 308 + i * 80;
        ctx.fillStyle = r.colour;
        ctx.fillRect(40, y - 14, 28, 6);
        text(ctx, r.name, 82, y - 10, `34px ${SANS}`, BRIGHT);
        text(ctx, r.note, 82, y + 20, `24px ${SANS}`, DIM);
        text(ctx, r.x, COL_X, y, `40px ${MONO}`, BRIGHT, 'right');
        text(ctx, r.y, COL_Y, y, `40px ${MONO}`, BRIGHT, 'right');
    });
}

function drawDiagram(ctx, p) {
    const topX = 900, topY = 64;
    const bobX = 940, bobY = 318;

    // Suspension bracket.
    line(ctx, topX - 50, topY, topX + 50, topY, SOFT, 8);
    // Mocap z from the suspension point, and the hanging line beside it.
    line(ctx, topX, topY, topX, bobY + 40, DIM, 3, [12, 10]);
    text(ctx, 'Mocap z', topX - 14, 200, `24px ${SANS}`, DIM, 'right');
    line(ctx, topX, topY, bobX, bobY, BRIGHT, 3);
    ctx.fillStyle = SOFT;
    ctx.beginPath();
    ctx.moveTo(bobX - 16, bobY);
    ctx.lineTo(bobX + 16, bobY);
    ctx.lineTo(bobX + 3, bobY + 36);
    ctx.closePath();
    ctx.fill();

    // Length: a dimension line parallel to the string.
    dimension(ctx, topX + 62, topY, bobX + 62, bobY);
    line(ctx, topX + 54, topY, topX + 76, topY, SOFT, 2);
    line(ctx, bobX + 24, bobY, bobX + 76, bobY, SOFT, 2);
    text(ctx, 'length', 1016, 170, `26px ${SANS}`, DIM);
    text(ctx, p.length, 1016, 208, `34px ${MONO}`, BRIGHT);

    // Swing: to either side of the weight.
    dimension(ctx, bobX - 58, bobY + 56, bobX + 58, bobY + 56);
    text(ctx, `swing ${p.swing}`, bobX, bobY + 92, `30px ${MONO}`, BRIGHT, 'center');
}

export function drawPlacard(ctx, p) {
    ctx.clearRect(0, 0, PLACARD_W, PLACARD_H);
    ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
    ctx.fillRect(0, 0, PLACARD_W, PLACARD_H);
    ctx.fillStyle = p.colour;
    ctx.fillRect(0, 0, 10, PLACARD_H);
    ctx.textBaseline = 'alphabetic';
    line(ctx, DIVIDER_X, 24, DIVIDER_X, PLACARD_H - 24, RULE, 2);
    drawTable(ctx, p);
    drawDiagram(ctx, p);
}
