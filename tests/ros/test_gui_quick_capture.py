# -*- coding: utf-8 -*-
"""Static-markup contract for the bar's quick-capture "+" (ros_ws/gui/js/quick-capture.js)."""
from __future__ import annotations

from pathlib import Path

GUI = Path(__file__).resolve().parents[2] / "ros_ws" / "gui"
HTML = (GUI / "index.html").read_text()
JS = (GUI / "js" / "quick-capture.js").read_text()
CSS = (GUI / "css" / "app-tabs.css").read_text()


def test_button_lives_in_the_bar_and_form_exists_once():
    bar = HTML[HTML.index('id="app-tabs"'):HTML.index('id="map-pane"')]
    assert 'id="quick-capture-btn"' in bar
    assert 'title="File a bug or idea in the map"' in bar
    for ident in ("quick-capture-btn", "quick-capture-form", "qc-title", "qc-note", "qc-file", "qc-cancel"):
        assert HTML.count(f'id="{ident}"') == 1
    for kind in ("bug", "idea", "feature"):
        assert f'name="qc-kind" value="{kind}"' in HTML
    assert 'value="bug" checked' in HTML
    assert 'js/quick-capture.js' in HTML


def test_button_sits_left_right_of_the_map_tab_and_says_what_it_does():
    """BUG-15 (owner): the control lives on the left, just right of the Map tab, not in the prefs group."""
    bar = HTML[HTML.index('id="app-tabs"'):HTML.index('id="map-pane"')]
    btn = bar.index('id="quick-capture-btn"')
    assert bar.index('id="tab-map"') < btn < bar.index('class="app-tabs-prefs"')
    assert '>+<span class="qc-label"> File new change request</span></button>' in bar
    assert 'white-space: nowrap' in CSS and '.qc-label { display: none; }' in CSS  # one line; "+" alone on a phone
    assert 'getBoundingClientRect' in JS  # the popover is placed under the button


def test_form_keys_never_reach_the_robot_tab():
    assert "form.addEventListener('keydown'" in JS
    assert "e.stopPropagation()" in JS
    assert "'Escape'" in JS


def test_ctrl_or_cmd_enter_files_from_any_control():
    # BUG-22: the chord is handled in the form's own keydown (so it works from the kind
    # radios and the buttons too), calls the busy-guarded file(), and stops the
    # browser's implicit Enter-submit from filing a second time.
    i = JS.index("form.addEventListener('keydown'")
    handler = JS[i:JS.index('});', i)]
    assert "e.key === 'Enter' && (e.ctrlKey || e.metaKey)" in handler
    assert 'e.preventDefault(); file();' in handler
    assert 'if (!title || busy)' in JS


def test_focus_goes_to_title_and_returns_to_button():
    assert "titleEl.focus()" in JS and "btn.focus()" in JS


def test_post_path_header_and_inbox_status():
    assert "/projects/${encodeURIComponent(pid)}/tasks" in JS
    assert "'/projects'" in JS
    assert "'X-Dev-User'" in JS
    assert "status: 'inbox'" in JS
    assert "MAP_PORT = 8765" in JS and "'/api/v1'" in JS
    assert "credentials:" not in JS


def test_failure_keeps_text_and_draft_key_used():
    assert "Map server unreachable - text kept" in JS
    assert "'jugglebot.quickCapture.draft'" in JS
    assert "setItem(DRAFT_KEY" in JS and "removeItem(DRAFT_KEY" in JS and "getItem(DRAFT_KEY" in JS
    # the draft is cleared only on the success path, after the ok check
    assert JS.index("if (!resp.ok)") < JS.index("clearDraft();\n        titleEl.value")


def test_context_block_has_time():
    assert "Filed from the Robot tab at" in JS


def test_popover_styled_under_the_bar():
    assert "#quick-capture-form" in CSS and "top: var(--app-tabs-height)" in CSS


def test_plus_button_keys_never_reach_chart_pause_or_trackbar():
    assert "for (const type of ['keydown', 'keyup', 'keypress'])" in JS
    assert "btn.addEventListener(type, (e) => e.stopPropagation())" in JS


def test_user_dismissals_are_ignored_while_a_request_is_in_flight():
    # Esc, Cancel and the "+" toggle all go through dismiss(), which respects busy
    assert "function dismiss() { if (!busy) closeForm(); }" in JS
    assert "cancelBtn.addEventListener('click', dismiss)" in JS
    assert "if (e.key === 'Escape') { e.preventDefault(); dismiss(); }" in JS
    assert "else dismiss();" in JS
    # closeForm() is called only by dismiss and by the success path (plus its definition)
    assert JS.count("closeForm()") == 3
    assert JS.index("clearDraft();\n        titleEl.value") < JS.index("closeForm();\n        showToast(`Filed")


def test_error_goes_to_the_toast_when_the_form_is_hidden():
    assert "if (form.hidden) showToast(text);" in JS
    assert "else errEl.textContent = text;" in JS
    # no filing path writes the error element directly any more
    body = JS[JS.index("async function file()"):JS.index("btn.addEventListener('click'")]
    # (the "Title is required" validation stays direct: the form is necessarily visible there)
    assert "errEl.textContent = await" not in body
    assert "errEl.textContent = 'Map server" not in body
    assert body.count("showError(") == 7  # + the three title-screen 409 paths


def test_post_timeout_warns_the_item_may_exist():
    assert "No answer from the map server - check the inbox before filing again" in JS
    # only after the POST was sent, and only for the abort
    assert "posted && e && e.name === 'AbortError'" in JS
    assert JS.index("posted = true;") < JS.index("api(`/projects/${encodeURIComponent(pid)}/tasks`")


def test_click_outside_the_open_form_dismisses_it_without_filing():
    """BUG-24: pointerdown outside form and toggle -> the busy-guarded dismiss(); never file()."""
    assert "document.addEventListener('pointerdown'" in JS
    i = JS.index("document.addEventListener('pointerdown'")
    line = JS[i:JS.index('\n', i)]
    assert "isOutsideClick(e.target)" in line and "dismiss()" in line and "file()" not in line
    assert line.rstrip().endswith("true);")  # capture phase
    fn = JS[JS.index("function isOutsideClick"):JS.index("function pad")]
    assert "!form.hidden" in fn and "!form.contains(target)" in fn and "!btn.contains(target)" in fn
    assert "function dismiss() { if (!busy) closeForm(); }" in JS


def test_effort_and_hardware_pills_are_optional_unselected_and_posted_only_when_chosen():
    """Item metrics (mapkit METRIC_ENUMS): the two a person knows at capture time."""
    form = HTML[HTML.index('id="quick-capture-form"'):HTML.index('id="map-pane"')]
    for v in ("xs", "s", "m", "l", "xl"):
        assert f'name="qc-effort" value="{v}"' in form
    for v in ("none", "bench-leg", "bench-hand", "robot"):
        assert f'name="qc-hardware" value="{v}"' in form
    pills = form[form.index('qc-pills'):form.index('id="qc-title"')]
    assert "checked" not in pills  # none preselected
    # same enums as the schema (the unit's single source of truth)
    from mapkit.items import METRIC_ENUMS
    import re
    assert tuple(re.findall(r'name="qc-effort" value="([^"]+)"', form)) == METRIC_ENUMS["effort"]
    assert tuple(re.findall(r'name="qc-hardware" value="([^"]+)"', form)) == METRIC_ENUMS["hardware"]
    # posted under the schema's own keys, and only when chosen
    assert "const PILL_GROUPS = ['effort', 'hardware'];" in JS
    assert "for (const g of PILL_GROUPS) if (pillValue(g)) payload[g] = pillValue(g);" in JS
    # the draft carries them and a filing clears them
    assert "effort: pillValue('effort'), hardware: pillValue('hardware')" in JS
    assert "clearPills();\n        closeForm();\n        showToast(`Filed" in JS
    assert ".qc-pills" in CSS


def test_pill_clicks_keep_the_form_isolated_and_the_dismiss_rules():
    # pill handlers live on the form, whose keydown still stops propagation; a pill is inside the
    # form, so a click on it is never an outside click
    assert "form.addEventListener('keydown'" in JS
    assert "!form.contains(target)" in JS
def test_focus_moving_into_the_map_iframe_dismisses_the_open_form():
    """BUG-24 reopened: a click inside the Map <iframe> never reaches document's pointerdown;
    window blur with the iframe as activeElement is the only signal, deferred one tick
    (activeElement is stale while blur dispatches) and routed through the busy-guarded dismiss()."""
    i = JS.index("window.addEventListener('blur'")
    block = JS[i:JS.index("form.addEventListener('submit'")]
    assert "setTimeout(" in block and "document.activeElement" in block
    assert "tagName === 'IFRAME'" in block and "!form.hidden" in block
    assert "dismiss()" in block and "file()" not in block


def test_title_screen_409s_are_handled_and_only_similar_can_be_overridden():
    # mapkit.similar via the map server's create: a 409 `duplicate` names the open Item
    # and files nothing (a retry after the timeout above lands here); a 409 `similar`
    # lists the matches and arms "File anyway" for that exact title only.
    assert "resp.status === 409" in JS
    assert JS.index("resp.status === 409") < JS.index("if (!resp.ok)")
    assert "j.code === 'duplicate'" in JS and "Already filed as ${matchLabel(j.duplicate)}" in JS
    assert "j.code === 'similar'" in JS and "fileBtn.textContent = 'File anyway'" in JS
    assert "if (allowSimilarFor === title) payload.allow_similar = true;" in JS
    # allow_similar is never set from the duplicate branch
    dup = JS[JS.index("j.code === 'duplicate'"):JS.index("j.code === 'similar'")]
    assert "allowSimilarFor" not in dup
    # the list is shown in the form (reopened if hidden), never only in the toast
    sim = JS[JS.index("j.code === 'similar'"):JS.index("Map server error 409")]
    assert sim.index("if (form.hidden) openForm();") < sim.index("allowSimilarFor = title;")
    # editing the title re-screens
    assert "titleEl.addEventListener('input'" in JS and "resetSimilar()" in JS
    # the similar list is multi-line text in the error element
    assert "white-space: pre-line" in CSS


def test_description_is_multi_line():
    """IDEA-6 (owner): the description assumes multi-line. A textarea never submits the form on a
    bare Enter, so Enter is a new line; Ctrl+Enter still files (the form-level keydown)."""
    assert '<textarea id="qc-note" rows="4"' in HTML
    assert '<input type="text" id="qc-note"' not in HTML
    assert "#quick-capture-form textarea" in CSS and "resize: vertical" in CSS
    assert "e.key === 'Enter' && (e.ctrlKey || e.metaKey)" in JS


def test_timeouts_allow_a_loaded_map_server():
    """2026-12-10: on a loaded box the map answered in 10-98 s; the old 3 s Map-tab probe called
    it unreachable and the old 8 s filing timeout reported filings that landed as "No answer"."""
    import re
    tabs = (GUI / "js" / "app-tabs.js").read_text()
    probe = int(re.search(r"const PROBE_TIMEOUT_MS = (\d+);", tabs).group(1))
    post = int(re.search(r"const TIMEOUT_MS = (\d+);", JS).group(1))
    assert probe >= 15000 and post >= 30000
