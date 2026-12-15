---
title: "Lean Sitting sheets: standing rules and one ABORT line stated once, stop_if optional, word caps in sheet check, GUI-first goals with a terminal fallback, one start-up card, and read-back do steps left to the debrief (after:)"
type: feature
date: 2026-12-15
status: complete
phase: "Sitting tooling"
related_issues: [FEAT-88]
files_changed:
  - mapkit/sheet.py
  - tests/sim/test_mapkit_sheet.py
  - tests/sim/test_sitting_debrief_protocol.py
  - .claude/commands/sitting-sheet.md
  - .claude/commands/sitting-debrief.md
  - docs/agents/map-writes.md
---

# Lean Sitting sheets

## What and why

The owner reported that Sitting sheets had become bloated: stop conditions never read, parameter
reads never run, a Ball Butler step that did nothing. An audit of the sheet of 2026-12-14 against
the operator's terminal history (`~/.zsh_history_ROS2`, `~/.zsh_history_General_1`) and the results
files of three Sittings measured it: 13,824 words, 38% of them `stop_if` text ("tell a Session"
71 times), 3 of 15 parameter reads run, no setup read-back run since 2026-12-09, Columns goals
flown from the GUI and never typed, and `record:` asks never filled in. The only stop that fired
in six launches was the Leg 0 SPINOUT.

The causes were in the generator and the checker, so the fix is there:

- `mapkit/sheet.py`: `stop_if` is optional; top-level `rules:` (standing rules, stated once) and
  `abort:` (the one stand-down sequence) are required by the author's check; word caps per field
  (`WORD_CAPS`, `_check_lean`), and "tell a Session" or "do steps N and M" are refused in a step.
  A new `after:` list leaves a `do:` step to the debrief, which lifts the verbatim-command rule
  for it. A GUI action carries its terminal command in `fallback:`. All of it is an author's
  rule: a flown sheet (`live=True`) and the 37 committed sheets are not re-judged.
- `/sitting-sheet`: section 2a says what goes on a sheet (the rules block, GUI first, counts as
  "at least N", no read-backs bar three named checks, one start-up card with labelled sub-steps,
  no Ball Butler step since FEAT-88, never start from the previous sheet).
- `/sitting-debrief`: carries out the `after:` steps and derives what `record:` no longer asks.

Owner decisions (2026-12-15): a Leg drop is recovered in the launch (E-stop button, re-home from
Stow, Level, Activate, carry on; a second drop ends the Sitting); no parameter read after a set;
any step an agent can do afterwards leaves the sheet. The map app renders the new fields
(jugglebot-map, branch `lean-sheets`).

## Verification

Tier 2 (tooling; readers by `grep -rn "sheet" mapkit tests tools .claude docs/agents`): run
2026-12-15, `pytest tests/sim/test_mapkit_sheet.py tests/sim/test_sitting_debrief_protocol.py
tests/sim/test_sitting_sections.py tests/sim/test_logbook_index.py tests/sim/test_logbook_front_matter.py
tests/sim/test_docs_links.py tests/ros/test_skill_node_nominate_launch_parity.py tests/sim/test_sitting_times.py -q`: **240 passed in 34.80 s**.

## Follow-up (2026-12-15): no standing rules block

The owner's first look at the page: "I don't like the Safety panel, either when expanded or
contracted. I already know these things." The pinned panel is removed from the app, the sheet
carries no `rules:` block (the author's check refuses one), and `abort:` stays, shown only when
the operator opens an ABORT chip. A hazard particular to one Sitting goes in its step's
`stop_if`. Run 2026-12-15, `pytest tests/sim/test_mapkit_sheet.py
tests/sim/test_sitting_debrief_protocol.py tests/sim/test_sitting_sections.py
tests/sim/test_docs_links.py -q`: **179 passed in 7.81 s**.
