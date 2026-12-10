/**
 * quick-capture.js - "+" in the Robot | Map bar: file a bug/idea/feature in the map.
 *
 * POSTs to the map server (same host, port 8765 - derived like app-tabs.js derives the
 * Map iframe URL) at /api/v1/projects/{pid}/tasks with status "inbox"; `X-Dev-User`
 * sets filed_by.  The map server must list this GUI's origin in MAP_CORS_ORIGINS (no
 * credentials are sent).  The map app live-updates from its own event stream, so the
 * Map iframe is not touched.
 *
 * Focus rules: opening moves focus into the title field, closing returns it to the "+"
 * button; every keydown inside the form stops propagation so no key reaches the Robot
 * tab's motion controls.  Ctrl+Enter (Cmd+Enter) files from any control in the form.  The draft (kind/title/note) is kept in localStorage under
 * DRAFT_KEY on every keystroke, restored on open, cleared on a successful filing.
 * Optional pill rows `effort` / `hardware` (none preselected; click a chosen pill again to
 * clear it) are POSTed as `effort` / `hardware` only when chosen (item metrics, BUG-30 spec).
 * A pointer-down outside the form and the "+" closes it like Esc (BUG-24), draft kept.
 * The same keyboard isolation covers the "+" button itself (Space on it must not reach the
 * chart pause or the replay trackbar).  While a request is in flight Esc, Cancel and the "+"
 * toggle leave the form open, so a late failure is visible; if the form is hidden anyway the
 * error goes to the fading confirmation element.  A timeout after the POST was sent says so:
 * the server has no idempotency key, so the Item may exist.
 * Title screen (mapkit.similar, enforced by the map server's create): a 409 `duplicate`
 * (an open Item already has this title - e.g. a retry after that timeout) names it and
 * files nothing; a 409 `similar` lists the near Items and turns File into "File anyway",
 * which resends the SAME title with `allow_similar`; editing the title re-screens.
 */

const MAP_PORT = 8765;
const API = (() => {
    const u = new URL(location.href);
    u.port = String(MAP_PORT);
    u.pathname = '/api/v1';
    u.search = '';
    u.hash = '';
    return u.href.replace(/\/$/, '');
})();
const FILED_BY = 'harrison';
const DRAFT_KEY = 'jugglebot.quickCapture.draft';
// 8 s reported a filing that DID land as "No answer" whenever the box was loaded
// (2026-12-10: a POST took 10-98 s); 30 s covers that, and an abort still says to check the inbox.
const TIMEOUT_MS = 30000;

const btn = document.getElementById('quick-capture-btn');
const form = document.getElementById('quick-capture-form');
const titleEl = document.getElementById('qc-title');
const noteEl = document.getElementById('qc-note');
const errEl = document.getElementById('qc-error');
const toast = document.getElementById('quick-capture-toast');
const fileBtn = document.getElementById('qc-file');
const cancelBtn = document.getElementById('qc-cancel');
let busy = false;
let toastTimer = null;
let allowSimilarFor = null; // the title whose similar-Items list the user has seen

function kindEl() { return form.querySelector('input[name="qc-kind"]:checked'); }
const PILL_GROUPS = ['effort', 'hardware'];
function pillValue(group) {
    const el = form.querySelector(`input[name="qc-${group}"]:checked`);
    return el ? el.value : '';
}
function clearPills() {
    for (const el of form.querySelectorAll('.qc-pills input')) el.checked = false;
}
// A radio cannot be unchecked by clicking it; pills are optional, so a second click clears.
let pillWasChecked = false;
form.addEventListener('pointerdown', (e) => {
    pillWasChecked = !!(e.target.closest && e.target.closest('.qc-pills label') &&
        e.target.closest('.qc-pills label').querySelector('input').checked);
}, true);
form.addEventListener('click', (e) => {
    const lab = e.target.closest && e.target.closest('.qc-pills label');
    if (!lab) return;
    const inp = lab.querySelector('input');
    if (pillWasChecked && inp.checked && e.detail > 0) {
        inp.checked = false; saveDraft();
        // A click on the label/span also fires a synthetic click on the input, which would
        // re-check the radio; cancelling the label's activation suppresses it.  A click on
        // the input itself must NOT be cancelled (that would restore its pre-click state).
        if (e.target !== inp) e.preventDefault();
    }
    pillWasChecked = false;
});

function saveDraft() {
    try {
        localStorage.setItem(DRAFT_KEY, JSON.stringify({
            kind: kindEl() ? kindEl().value : 'bug', title: titleEl.value, note: noteEl.value,
            effort: pillValue('effort'), hardware: pillValue('hardware'),
        }));
    } catch (e) { /* storage blocked: the form still works */ }
}
function clearDraft() { try { localStorage.removeItem(DRAFT_KEY); } catch (e) { /* ignore */ } }
function restoreDraft() {
    try {
        const d = JSON.parse(localStorage.getItem(DRAFT_KEY) || 'null');
        if (!d) return;
        titleEl.value = d.title || '';
        noteEl.value = d.note || '';
        const r = form.querySelector(`input[name="qc-kind"][value="${d.kind}"]`);
        if (r) r.checked = true;
        clearPills();
        for (const g of PILL_GROUPS) {
            const p = d[g] && form.querySelector(`input[name="qc-${g}"][value="${d[g]}"]`);
            if (p) p.checked = true;
        }
    } catch (e) { /* corrupt draft: ignore */ }
}

function openForm() {
    restoreDraft();
    errEl.textContent = '';
    // Drop the popover under the button, kept on-screen at narrow widths.
    const left = Math.round(btn.getBoundingClientRect().left);
    form.style.left = Math.max(4, Math.min(left, window.innerWidth - 284)) + 'px';
    form.hidden = false;
    btn.setAttribute('aria-expanded', 'true');
    titleEl.focus();
}
function resetSimilar() {
    allowSimilarFor = null;
    fileBtn.textContent = 'File';
}
function matchLabel(m) {
    return `${m.short_id || m.stem} (${String(m.status).replace('_', ' ')}) ${m.title}`;
}

function closeForm() {
    form.hidden = true;
    btn.setAttribute('aria-expanded', 'false');
    btn.focus();
}

/** Close on the user's behalf: never while a request is in flight (the failure must stay visible). */
function dismiss() { if (!busy) closeForm(); }

/** True when a pointer-down landed outside the open form and outside the "+" toggle (which handles its own click). */
function isOutsideClick(target) {
    return !form.hidden && !form.contains(target) && !btn.contains(target);
}

function pad(n) { return String(n).padStart(2, '0'); }
/** Local wall-clock ISO-8601 with UTC offset, e.g. 2026-10-25T18:05:19+11:00. */
function localIso(d) {
    const off = -d.getTimezoneOffset();
    const sign = off >= 0 ? '+' : '-';
    const a = Math.abs(off);
    return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}T` +
        `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}` +
        `${sign}${pad(Math.floor(a / 60))}:${pad(a % 60)}`;
}

// The GUI does not expose the rosbag recording name (only the camera-recorder state),
// so the context block carries the time alone.
function buildBody(note) {
    const ctx = `Filed from the Robot tab at ${localIso(new Date())}.`; // wall-clock: filing time is real time, never replay time
    return note ? `${note}\n\n${ctx}` : ctx;
}

async function api(path, opts) {
    const ctl = new AbortController();
    const t = setTimeout(() => ctl.abort(), TIMEOUT_MS);
    try {
        return await fetch(`${API}${path}`, { ...opts, signal: ctl.signal });
    } finally {
        clearTimeout(t);
    }
}

async function errorText(resp) {
    try {
        const j = await resp.json();
        const d = j && (j.detail || j.error || j.message);
        if (typeof d === 'string') return d;
        if (d) return JSON.stringify(d);
    } catch (e) { /* not JSON */ }
    return `Map server error ${resp.status}`;
}

function showToast(text) {
    toast.textContent = text;
    toast.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => toast.classList.remove('show'), 3000);
}

/** Show a filing error in the form; if the form is hidden, in the fading confirmation instead. */
function showError(text) {
    if (form.hidden) showToast(text);
    else errEl.textContent = text;
}

async function file() {
    const title = titleEl.value.trim();
    if (!title || busy) {
        if (!title) { errEl.textContent = 'Title is required'; titleEl.focus(); }
        return;
    }
    busy = true;
    fileBtn.disabled = true;
    errEl.textContent = '';
    let posted = false; // true once the POST (the only request that creates an Item) is on the wire
    try {
        const pr = await api('/projects', { method: 'GET' });
        if (!pr.ok) { showError(await errorText(pr)); return; }
        const projects = await pr.json();
        const pid = projects && projects[0] && projects[0].id;
        if (!pid) { showError('Map server has no project'); return; }
        posted = true;
        const payload = {
            kind: kindEl() ? kindEl().value : 'bug',
            title,
            description: buildBody(noteEl.value.trim()),
            status: 'inbox',
        };
        for (const g of PILL_GROUPS) if (pillValue(g)) payload[g] = pillValue(g);
        if (allowSimilarFor === title) payload.allow_similar = true;
        const resp = await api(`/projects/${encodeURIComponent(pid)}/tasks`, {
            method: 'POST',
            headers: { 'Content-Type': 'application/json', 'X-Dev-User': FILED_BY },
            body: JSON.stringify(payload),
        });
        if (resp.status === 409) {
            const j = await resp.json().catch(() => null);
            if (j && j.code === 'duplicate' && j.duplicate) {
                clearDraft(); // the Item exists: nothing to keep for a later filing
                showError(`Already filed as ${matchLabel(j.duplicate)} - not filed again`);
                return;
            }
            if (j && j.code === 'similar' && Array.isArray(j.similar) && j.similar.length) {
                // The list must be read in the form, never in the fading one-line toast,
                // before "File anyway" is offered: reopen a form hidden mid-request.
                if (form.hidden) openForm();
                allowSimilarFor = title;
                fileBtn.textContent = 'File anyway';
                showError('Similar items exist - check them, then File anyway:\n' +
                    j.similar.map((m) => '- ' + matchLabel(m)).join('\n'));
                return;
            }
            showError((j && typeof j.detail === 'string') ? j.detail : 'Map server error 409');
            return;
        }
        if (!resp.ok) { showError(await errorText(resp)); return; }
        clearDraft();
        titleEl.value = '';
        noteEl.value = '';
        resetSimilar();
        clearPills();
        closeForm();
        showToast(`Filed: ${title}`);
    } catch (e) {
        showError(posted && e && e.name === 'AbortError'
            ? 'No answer from the map server - check the inbox before filing again'
            : 'Map server unreachable - text kept');
    } finally {
        busy = false;
        fileBtn.disabled = false;
    }
}

btn.addEventListener('click', () => { if (form.hidden) openForm(); else dismiss(); });
cancelBtn.addEventListener('click', dismiss);
// BUG-24: a click anywhere outside the open form closes it, like Esc/Cancel (busy-guarded by
// dismiss(); the draft stays in localStorage, so reopening restores it).  Capture phase so a
// handler that stops propagation elsewhere cannot hide the click.
document.addEventListener('pointerdown', (e) => { if (isOutsideClick(e.target)) dismiss(); }, true);
// The Map pane is an <iframe> (app-tabs.js): a pointer-down inside it never reaches this
// document, but focus moving into it blurs the window with the iframe as activeElement.
// Deferred one tick because activeElement is not yet updated while blur dispatches.
window.addEventListener('blur', () => {
    setTimeout(() => {
        const a = document.activeElement;
        if (!form.hidden && a && a.tagName === 'IFRAME') dismiss();
    }, 0);
});
form.addEventListener('submit', (e) => { e.preventDefault(); file(); });
form.addEventListener('input', saveDraft);
titleEl.addEventListener('input', () => { if (allowSimilarFor !== null) { resetSimilar(); errEl.textContent = ''; } });
form.addEventListener('change', saveDraft);
// Nothing typed in the form may reach the Robot tab's motion-control key handlers.
form.addEventListener('keydown', (e) => {
    e.stopPropagation();
    if (e.key === 'Escape') { e.preventDefault(); dismiss(); }
    // Ctrl+Enter / Cmd+Enter files from any control, as in the map app's new-item form
    // (BUG-22). preventDefault stops a text field's own Enter-submit firing a second time;
    // file() ignores a press while a request is in flight.
    else if (e.key === 'Enter' && (e.ctrlKey || e.metaKey)) { e.preventDefault(); file(); }
});
form.addEventListener('keyup', (e) => e.stopPropagation());
form.addEventListener('keypress', (e) => e.stopPropagation());
// The "+" button sits in the bar, outside the form: Space/Enter on it must not reach the
// chart pause (telemetry-charts.js) or the replay trackbar handler either.
for (const type of ['keydown', 'keyup', 'keypress']) {
    btn.addEventListener(type, (e) => e.stopPropagation());
}
