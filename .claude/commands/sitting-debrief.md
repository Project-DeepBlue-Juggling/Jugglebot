---
description: Debrief the Sitting(s) flown since the last debrief: first flush the Sitting sheet's results from the map app, then ANALYSE the new launch logs and rosbags against the open Items and plans (inventory, derived verdicts the owner confirms once, per-killer diagnosis, crosswalk, write-backs), then close the paperwork - write each Item's ## Sitting result from the confirmed verdicts, merge the passed Items' held branches into main one by one, return the live checkout to main, rebuild if ros_ws changed, commit docs/records.md, file follow-ups from the notes, write the logbook entry, regenerate the Sitting index, then CARRY OUT the offline work the next Sitting needs (fixes, chosen defaults, studies; owner decisions asked once). Invoke with /sitting-debrief [<date>] [--dry-run]. Runs in ~/Desktop/Jugglebot under the single-writer rule.
---

# Sitting debrief

(Formerly `/sitting-wrapup`; that command's paperwork is sections 2 to 6 below, unchanged.)

The morning or post-Sitting Session's one prompt. The owner's share of the Sitting was the
hardware steps and the result boxes in the map app; everything that is git, tests and
paperwork is this command. The owner's share of a flown sheet is notes only (done, problem or
skipped, plus a few words per step); the verdicts are this command's: derived from the logs,
confirmed by the owner once. The Sitting index (`docs/runbook.md`) is only an index of the
waiting Items and holds no steps and no close-out; the step-by-step page is the Sitting sheet
(`map/sheets/<name>.yaml`, results beside it in `<name>.results.yaml`).

Arguments: `$ARGUMENTS` (`<date>` = the Sitting's date, the one in the `## Sitting result
(<date>)` headings (optionally `(<date> HH:MM)`, time informational) and in `night-shift/sitting-<date>`; with no date, every Sitting since the
last debrief is in scope; `--dry-run` = run the analysis (section 1) and the derived-verdict table
(section 1.C), write nothing to the repo or the map, and stop after the verdict table).

Two phases. **Analysis (section 1)** reads the new test data against the ongoing research,
derives the verdicts, and ends with write-backs to Items, plans and the logbook. **Paperwork
(sections 2 to 6)** is the close-out, unchanged from `/sitting-wrapup` apart from where the
results come from.

## 0. Where you are, and the rules

- You run in `~/Desktop/Jugglebot`, the live checkout, on `main`. **Single-writer rule**: a
  peer Session may be live here. `git fetch && git status -sb` first; a working tree with
  changes you did not make, or `origin/main` ahead of local, means **pause and say what you
  see** before any git write. Never `git stash`, never `git branch -f`, never a force-push.
- **Merges never happen in this working tree.** `tools/sitting_merge.sh` (section 3) makes a
  scratch worktree per Item, `temp/debrief/wt-<ID>` (gitignored), merges there (the suite runs in `land`'s gate), and pushes the gated tip to `origin/main`; this checkout only follows with
  `git pull --ff-only`. A failed merge leaves the branch held with the conflict named; it is
  never resolved by guesswork and never by taking either side wholesale. The two exceptions
  are the pages `python -m mapkit gen` writes and the Item's own `map/` file (`main` is the
  authority for map state), which the script takes from `main` before it regenerates.
- **Commit the Sitting's records and learner Memory first**, before the first `prepare`, so the
  suite runs on a `main` that already holds them (the 2026-11-13 debrief went red on `main`
  only after its records commit). The robot writes its ledger and Memory under `temp/runtime/`
  (gitignored), so first run `python tools/runtime_records.py merge` (`status` shows what it
  will do): it copies them back into `docs/records.md`,
  `temp/learn/<plant_id>/memory_v2.csv` and the human Catch rows `temp/learn/<plant_id>/human_catch_v1.csv`. Exit 2 = a file was refused and the message says what
  differs (e.g. `docs/records.md` changed since the seed): ask the owner, then rerun with the
  answer (`--resolve-records keep-runtime|keep-tracked`). Exit 3 = a Sitting looks live: stop
  and ask. Then `docs/records.md`, `temp/learn/jugglebot/memory_v2.csv` and (when present) `temp/learn/jugglebot/human_catch_v1.csv` are committed on
  `main` and pushed, on their own, with the `Logbook-Entry: <date>-sitting-debrief` trailer.
- Nothing here powers hardware. The Sitting is over.

## 0a. Flush the Sitting sheet's results

The operator's notes live in the map app's clone until the app pushes them. Make that happen
first, so they reach `main`: for each sheet in scope (`ls map/sheets/<date>-*.yaml`; `<name>` is the
file name without `.yaml`)

```
curl -sS -X POST http://localhost:8765/api/v1/sheets/<name>/close
```

It answers `flushed: true` only after the push; then `git pull --ff-only` (this checkout's
single-writer check from section 0 has already passed). Anything else means the notes are not on
`main`: **do not hand-copy the results file** from the app's clone
(`~/map-live/Jugglebot/map/sheets/<name>.results.yaml` holds it on disk, so nothing is lost).
App down (connection refused): start it (`systemctl --user start jugglebot-map`) and call again,
or ask the owner. An error body or a non-`true` `flushed`: report it verbatim and ask the owner;
do not go on to the analysis on a results file you could not flush.

## 1. Analyse the data (before any paperwork)

Writing-for-agents rule: you orchestrate and synthesise; sub-agents read the logs. Scope is
every launch log under `~/.ros/log/` (`temp/logs/launch_<date>_<n>.log` exists only when the
operator's tee worked, so `~/.ros/log/<date>-*/launch.log` is the complete source) and every rosbag under `~/Desktop/rosbags/` newer than
the last debrief entry (or the day of the date argument). The Sitting's records and Memory are
written to the gitignored `temp/runtime/` (Phase C8) and section 4.3 merges them back, so a
dirty `docs/records.md` or `temp/learn/jugglebot/memory_v2.csv` before then is a surprise. No
robot, no GUI writes: this is reading.

**A. Inventory (you, not an agent).** In a scratchpad `context.md` list, per launch log, with
line numbers: every Attempt start (`grep -n ' started:' launch.log`: the line is `<pattern> ... started:`),
every end (`grep -n ' ENDED' launch.log`: reason) and every success (`grep -nE ' done.*: [0-9]+/[0-9]+ caught'`:
`<pattern> done...: N/M caught`; the older `goal dispatched (pattern=` and `ENDED (.*caught` greps
match nothing or too little on current logs), plus the bag path and the sheet the Sitting flew
(`map/sheets/<name>.yaml` and `<name>.results.yaml`: its steps, each verdict-carrying Item's
step and the Item's `pass:` criterion, the owner's notes per step). **Also list the sheet's
`after:` entries** (`{item, do, how}`): each is a `do:` step of an Item that the sheet left to
you, because it needs no hands at the robot (a count, a grep, a read-back of a value the launch
log or the bag holds). Carry every one out in B below, from the logs and the bag, and put its
result in that Item's evidence; one you cannot do from the data is said so in the table, never
skipped silently. The same goes for what a card's `record:` no longer asks for: clock times,
counts, end codes and the bag directory are yours to derive (owner, 2026-12-15). A Sitting flown with no sheet
has no such file: use the Items' own `## Sitting` sections (`do:`, `pass:`, `record:`). Then ONE
`AskUserQuestion`: (1) the verdict source is not asked: on a schema 2 sheet you derive every
verdict from the logs and the owner confirms the table once (a sheet-less or schema 1 Sitting,
whose results were typed live, keeps its typed verdicts, section 2), so question 1 is the Sitting's
date scope if the `<date>` argument was absent, else dropped; (2) fix scope, default = diagnose and fix non-threshold bugs, while any
limit, margin or guard change comes back as an owner decision with the numbers; (3) physical
observations the logs cannot hold (sounds, a ball that looked wrong, a rig change). Put the
answers in `context.md`; every unit below reads it.

**B. Parallel units** (one `Agent` each, Sonnet by default; Opus only for diagnosis that is
safety- or control-bearing, one line of justification in its brief; each under ~80 tool
calls, writes `<unit>.md` to the scratchpad, reports only its path and a verdict line):
1. *Sheet verdicts*, which also does the *after steps*: for every `after:` entry of the sheet, carry
   out its `how` against the logs and the bag and output Item, do index and result (or "not
   derivable from the data"); the result joins that Item's evidence. Then, for every verdict-carrying Item of every step (`pass: true` on the step's
   `serves`, `python -c` over `mapkit.sheet.verdict_items`), extract exactly what the step's
   `record:` line and the Item's `pass:` criterion ask, from the logs and bags, and judge the
   criterion literally. Output per Item: `verdict` (`pass` | `fail` | `data` | `inconclusive`),
   `evidence` (the log or bag path plus the measured value) and `criterion` (the step's pass
   text VERBATIM). The owner's notes are leads to where to look, never the verdict. A criterion
   that needs a number the logs lack is `inconclusive`, never `pass`; `data` is a flight that
   produced readings but has no pass/fail criterion. A sheet-less Sitting does the same per
   Item from its `## Sitting` section's `pass:`.
2. *One diagnosis unit per attempt-killer class*: group the `ENDED` reasons (guard latches,
   limit-margin trips, missed catches, timeouts...). Each unit first tests the open Item's
   hypothesis against the new data (confirm, refute, or cannot tell, with the evidence lines)
   before proposing a new one. A refuted hypothesis is stated as withdrawn, not rescued.
3. *Crosswalk*: which open plan steps, plan Questions and Items (`python -m mapkit items
   --open --json`, `docs/patterns.md` rungs) this data can advance, and what each still needs.
4. *Trapped-Ball scan* (you, standing, every bag, before the Hand-stall and missed-Catch units start):
   `source ~/Desktop/PDJ_venv/venv/bin/activate; for b in <each bag>; do python tools/trapped_ball_finder.py $b [--hand-csv <Hand capture csv>] > temp/logs/trapped_$(basename $b).txt; done`
   (5-12 min per bag, run them in parallel). Copy each report's section (b) and the UNDER_HAND dwells into
   the scratchpad `context.md` and hand every Hand stall and every under-Hand dwell to the diagnosis units.
   A stall that says TRAPPED MARKER COINCIDES is BUG-84 confirmed for that event (marker position and the
   Ball it traces to); one that says "cannot see" is stated as such and never read as "refuted"; a
   Ball-origin question in a missed-Catch unit reads the dwell list for that Ball (a Ball the Tracker dropped
   can still sit under the Cup). A Hand stall is never judged from the Tracker's ball tracks alone: `/balls`
   drops a Ball once it jostles on the Platform.

**C. Synthesis and the one confirmation (you).** Read the unit files, not the logs.

1. *Derive.* Write the verdicts into the results file (not under `--dry-run`): a scratchpad YAML
   `{<step n>: {<Item ID>: {verdict, evidence, criterion, by: sitting-debrief <date>}}}` for every
   verdict-carrying Item, then `python -m mapkit sheet derive <name> <file.yaml>`. Never guess a pass:
   `inconclusive` when the logs cannot decide.
2. *One table.* Show the owner ONE table, `Item | step | criterion | measured | derived`, with the
   killer class and proposed write-back per row, and ask the owner to confirm or flip rows, once.
   The owner's notes were leads, never the verdict. `--dry-run` stops here (it wrote nothing,
   so it shows the table from your unit files only).
3. *Apply flips,* if any: edit the YAML's `verdict` (keep the criterion and say in `evidence`
   that the owner flipped it), re-run `derive` (it replaces the earlier set), then
   `python -m mapkit sheet confirm <name> --at "YYYY-MM-DD HH:MM" [--changed <ID> ...]` (the
   owner's confirmation time; `--changed` names the flipped Items). It refuses until every
   verdict-carrying Item has a derived entry.
4. *Close.* `python -m mapkit sheet close <name>` writes each Item's `## Sitting result` exactly
   once, from the confirmed verdicts (it refuses an unconfirmed or already closed file, and a
   schema 1 file, whose verdicts already went into the Items live). Those Item files and the
   results file ride in the debrief commit. Several sheets: derive, confirm and close each.

Then the write-backs, in this order:
- Item progress notes and closes: `python -m mapkit item set-status <ID> <status> --note "..."`
  (no `--commit`; the files ride in the debrief commit);
- new Items for new facts: `python -m mapkit item new <bug|feature|idea> ...`;
- plan status lines and the `docs/patterns.md` rung status the data moves;
- non-threshold fixes the owner's scope allows, each its own gate-scoped change (carried out in section 5a, after the debrief commit); threshold
  changes (limits, margins, guards) are listed as owner decisions with the numbers and not made;
- the logbook entry `logbook/<date>-sitting-debrief.md` (written at section 5): full
  investigation form with a Discussion if any hypothesis was withdrawn or reframed, short form
  otherwise.
Then go on to sections 2 to 6.

## 2. Read the results

1. **From a sheet (schema 2 results, the default).** The confirmed table of section 1.C is the
   result set: after `sheet close` each verdict-carrying Item holds one `## Sitting result
   (<date> HH:MM)` section whose text is the owner's note plus `(sheet <name>, step <n>)` and
   `[derived: <evidence>]`. The results file also holds what exists nowhere else: a `problem` or
   `skipped` step and any step note (a `skipped` step was not flown, so it is no evidence either
   way for the Items it serves). An earlier typed or derived result on an Item is reported in the
   table, never acted on.
2. **Fallback: a Sitting flown without a sheet, or from a schema 1 sheet** (results typed
   straight onto Items, verdicts saved live). `python -m mapkit items --open --json` and, for
   every hardware Item (`hardware` bench-leg, bench-hand or robot), read its body for
   `## Sitting result (<date>)` sections (the heading may carry a trailing `HH:MM`, informational;
   scope by the date part; parser: `mapkit.sitting.parse_sitting_results`) newer than the last
   debrief (the last debrief's date is the newest `logbook/*-sitting-debrief.md` or older
   `logbook/*-sitting-wrapup.md` entry; none = all of them). A schema 1 sheet's
   `map/sheets/<name>.results.yaml` is read alongside: a `problem` or `skipped` step and any
   step comment exist nowhere else. **An Item with several results from one Sitting: the last in
   file order is its verdict** (a re-save appends, so an earlier `pass` may have been
   corrected). Report the earlier ones in the table, never act on them; if the last differs from
   the results file's verdict for that Item, stop and ask. These typed verdicts are reconciled
   against section 1's log-derived ones in the C table, and the owner confirms that table once.
3. For each result: Item, verdict (`pass`, `fail`, `data`, `inconclusive`, or the typed
   `pending`), notes, and the held branch the Item's `## Sitting` section names (if any). List
   them in a table before touching anything.
4. A `pending` (typed, fallback path only) or `inconclusive` result means the logs and the owner
   could not judge the criterion: it is neither closed nor merged, and gets a Progress line
   `Flown at the Sitting of <date>, verdict unresolved: <what is missing>` so the next sheet
   keeps it. `data` closes nothing either: a Progress line with the readings. The section stays
   on the Item as the record of what was flown.

## 3. Merge the passed Items, one at a time

For each result whose confirmed verdict is `pass` (`fail`, `data` and `inconclusive` never merge;
on the fallback path a typed `pending` counts once resolved to pass) AND a held branch `night-shift/<d>-<ID>` (the
`branch:` line of its `## Sitting` section; if the section has none, still look for
`git branch -r --list 'origin/night-shift/*-<ID>'` before treating the pass as a plain check,
so held software work is never dropped), land it with `tools/sitting_merge.sh`, the only path
from a held branch to `main` (closeout C10; its header has every rule and exit code, and
`tests/sim/test_sitting_merge.py` pins them). The branch was gated against an older `main`, so
`prepare` brings it up to date and `land`'s gate runs the full suite on the merged tip (owner, 2026-11-07; the gate runs it itself since FEAT-51, `prepare` runs none): a Sitting pass
says the flown code works; only this says it still works beside what has landed since. The
flown branch stays as it is on the remote until it lands. Be on `main` first, with the records
and Memory already committed (section 0). One Item at a time, `prepare` to `land`: a land moves
`main`, and the next Item's `land` refuses a `main` its `prepare` did not see.

1. `tools/sitting_merge.sh prepare --branch night-shift/<d>-<ID> --item <ID> --work ~/Desktop/Jugglebot/temp/debrief`
   (a few minutes at most: `prepare` runs no suite; it refuses a live robot session, exit 3). It ends `PREPARED <ID> <tip>`, or `REFUSED <code> <reason>`.
2. One `audit-reporter` agent (`model: sonnet`) on `temp/debrief/diff-<ID>.patch`; you write its
   result to `temp/debrief/audit-<ID>.md`, findings marked as in the night's 2e, ending with
   `Audited HEAD: <tip>` and `Behaviour-affecting findings open: <n>`. Narrative findings are
   recorded, not applied: any commit after `prepare` makes `land` refuse (exit 9). A branch that touches
   `mapkit/` also needs `tools/night_shift_nonet.sh tools/night_shift_app_suite.sh --app ~/night-shift/jugglebot-map --mapkit temp/debrief/wt-<ID> --log temp/debrief/app-<ID>.log` (condition (h)).
3. `tools/sitting_merge.sh land --branch night-shift/<d>-<ID> --item <ID> --work ~/Desktop/Jugglebot/temp/debrief`,
   with `run_in_background` (about 15 minutes: it waits for the suite lock and the gate runs the full suite itself,
   so never wrap it in `flock`). It refuses a live robot session (exit 3), then runs the base's gate with `--waive c`:
   the hardware pass overrides ONLY the hardware
   condition. The gate's suite log is `<verdicts>/gate-<tip12>.log`; a red or timed-out suite is exit 7, any other
   HOLD is exit 13, and (i), the collected-test floor, is never waivable. `LANDED` means `main` is now exactly the gated tip. A `HOLD` (open audit findings,
   a normative radius, an open question, a changed `owner` rating: condition (g), which no waiver
   clears) keeps the branch held with the reasons in the summary; the Sitting result stays on the Item.

- `TOOK MAIN's copy of map/<file>` (also in `temp/debrief/prepared-<ID>`): the Item's own file conflicted
  and `main`'s copy was kept; the branch's copy is `temp/debrief/branch-copy-<ID>.md`. Anything
  its body adds that `main` lacks goes into the Item when you close it, under a
  `## From the branch (<date>)` heading.
- A refusal is never worked around. `5` (a conflict outside the generated pages and the Item's
  own file, another Item's `map/` file included): the Item stays `in_progress`, the branch
  stays held, the summary names the files. `7` (the suite was red or timed out inside `land`: the branch stays held, the log path is in the summary), `13` (any other HOLD), `3` (a live robot session: stop, `prepare` and `land` wait for the owner), `8` (no prepare record: `prepare` first), `9` (a commit after `prepare`: `prepare` again), `12` (`main`
  moved): `prepare` again, once; if it moves again the branch stays held: `main kept moving`.
  `4` (a frozen path, gate condition (f)): the script has no flag for it; such a branch is merged
  by hand in a day Session at the owner's say-so, named in the summary as not gated. Go on to the
  next Item (per-Item merges keep one failure from blocking the rest; never merge the candidate
  branch `night-shift/sitting-<date>` itself, it is a build product).
- A merge that lands: close the Item with the Sitting as evidence:
  `python -m mapkit item set-status <ID> complete --note "Passed at the Sitting of <date>: <one line from the notes>" --link logbook/<date>-sitting-debrief.md`
  plus `--link` for the branch's own logbook entry (no `--commit`; its paths ride in the debrief commit below).
- A `fail` verdict: the Item stays `in_progress`; append the headline of the notes as a
  Progress line (`set-status <ID> in_progress --note "Failed at the Sitting of <date>: <headline>"`,
  no `--commit`); its branch stays held and its `## Sitting` section is read again by the next `/sitting-sheet`
  (edit the section if the notes say the `do:` or `pass:` was wrong).
- A `pass` with no branch anywhere (a plain check): close the Item the same way, no merge.
- The candidate branch `night-shift/sitting-<date>` is built before the Sitting by the owner or
  the preparing Session with `tools/night_shift_candidate.sh --date <date> --push`; it is only
  what the robot ran, never what merges.

## 4. Return the live checkout and rebuild

1. `git fetch && git pull --ff-only` (the lands moved `origin/main`; the auto-pull may already
   have followed). `git status -sb` must read `## main...origin/main` plus only the files this
   command changed. If the checkout is somehow still on `night-shift/sitting-<date>`,
   `git checkout main`.
2. If any merged branch touched `ros_ws/`: `cd ros_ws && colcon build --packages-select
   jugglebot_interfaces jugglebot` (both, always: `jugglebot` alone installs new node code over an
   old interface, and the mismatch only shows at the first service call) and say so.
3. `python tools/runtime_records.py status`: every file should read `in step` or `absent`
   after section 0's merge. If a launch ran since then, run the merge and the records commit of
   section 0 again.

## 5. Follow-ups, logbook, Sitting index, commit

1. For every note that names a new problem or idea, file it:
   `python -m mapkit item new <bug|feature|idea> "<title>" --body "<the note, with the Item and date>" --link map/<stem>.md --priority <p>` (no `--commit`; the files ride in the debrief commit).
   Rate it when you know the answer.
2. Write `logbook/<date>-sitting-debrief.md` (short form: the results table, what merged with
   SHAs, what stayed held and why, follow-ups filed, the rebuild if any); step 4 gives it its
   `logbook/INDEX.md` row.
3. Record the measured times, once per closed sheet: `python tools/sitting_times.py record <name>` (it reads the launch logs
   and writes the sheet's wall time, launches, Patterns and best-effort step rows to `docs/sitting-times.csv`; a re-record
   replaces that sheet's rows; an Attempt it cannot place on a step is reported as off-sheet or recorded with a `low` or
   `medium` confidence, never a refusal. It exits non-zero and writes nothing only when the sheet is missing or not closed,
   or no launch log is found: then follow its message (`--log <launch.log>`), and never hand-write rows). Stage `docs/sitting-times.csv` in the debrief
   commit, then run `python tools/sitting_times.py report` and paste its lines for the Patterns flown into the logbook entry under a
   `## Estimates` heading.
4. `python -m mapkit gen` (`logbook/INDEX.md` gains the entry's row; the Sitting index `docs/runbook.md` drops the passed Items and keeps
   the failed ones; the project-map page follows the status changes).
5. `./run_tests.sh` (each merged branch passed the full gate on its updated tip; the merged
   result gets the per-commit gate here, the nightly covers the rest tonight). Red: stop, say
   which test, do not commit, and name the landed SHAs (already on `origin/main`, each the tip
   its gate recorded MERGE for) for the owner to decide. Never revert or reset them away.
6. One commit: `docs(sitting): debrief <date> - <n> passed, <m> merged, <k> held` with the
   trailers `Logbook-Entry: <date>-sitting-debrief` and
   `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` (the commit holds the Items' new
   `## Sitting result` sections, each closed sheet's `<name>.results.yaml` and `docs/sitting-times.csv`); `git fetch && git status -sb`
   again; `git push origin main`. Then push nothing else. If `origin/main` has moved and the push is
   rejected: section 0 applies, so pause and say what you see.

## 5a. Offline work before the next Sitting (do it, do not only list it)

The debrief does not end at the commit. After section 5's push, carry out every piece of offline
work the next Sitting should not fly without, in this same Session, and say so in section 6
(owner, 2026-12-11: the debrief used to end with a list the owner then had to ask for).

**What counts.** Read the diagnosis unit files and the Items this debrief touched or filed, and
take everything that needs no hardware:
- a fix for a defect this Sitting exposed, when the diagnosis is confirmed in writing;
- a default the owner chose at the confirmation (a switch that passed and becomes the default);
- an offline study that a new Item asks for (a bag replay, a probe run), and the fix it specifies
  when that fix is small and not a threshold;
- an operator-facing gap the Sitting showed (a log line the sheet promised and the console never
  printed, a FAULT line with no reason, a refusal with no instruction);
- an Item's `## Sitting` section the results made stale, rewritten so the next `/sitting-sheet`
  reads the right steps.

**What does not.** A limit, margin or Guard change; a change to what the robot does on its own
that the owner has not seen (a new motion, a new automatic retry, a new refusal); anything whose
diagnosis is a hypothesis. Each goes to the owner as ONE `AskUserQuestion` with the numbers and
a recommendation, asked while the rest of the work proceeds. What the owner approves joins the
work; what the owner declines is recorded on its Item, with the date, and not asked again.

**How.** The rules are the repo's, not new ones:
1. One scratch worktree and branch per unit (`git worktree add <scratchpad>/wt-<unit> -b
   offline/<unit> origin/main`); never the live checkout. One `Agent` per unit under about 80
   tool calls, Sonnet by default, Opus only for a safety- or design-bearing unit with one line of
   justification; the brief names the diagnosis file, the invariant, the tests to add, and "no
   `./run_tests.sh`, no push".
2. Planned motion changed: run the usual checks (the sim gate for the Pattern, planned counts
   beside the last recorded ones) and put the numbers in the logbook entry.
3. Integrate the units on one branch, then ONE gate on the integration, scaled by the tier rule
   in `CLAUDE.md` (`flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` when `controller/`,
   `sim/` or planned motion is touched, and always before the next Sitting). A scoped run is not
   the gate.
4. Each landed change has its logbook entry (short form), closes or progresses its Item in the
   same commit, carries the `Logbook-Entry:` trailer and is pushed `HEAD:main`. A change under
   `ros_ws/` is followed by the build of BOTH packages (section 4.2).
5. A unit that is built but must not land yet (it waits for the owner's answer, or its gate is
   red) is pushed as a held branch `offline/<unit>`, named on its Item with the tip and what it
   waits for. Never leave finished work only in a scratch worktree.
6. Read-only hardware reads the owner asks for (a drive's configuration over USB) are saved under
   `temp/odrive_configs/<date>_readback/` and compared with the last backup; nothing is written
   to a drive.

Stop when nothing is left that can be done without the owner or the robot. Section 6 then lists,
in this order: landed (SHA, gate triple), held (branch, why), declined or waiting on the owner,
and what only a Sitting can decide.

## 6. Finish

Say, in three lines: results read (passed / failed), merged and closed (with SHAs), held
(with why). Then the offline work of section 5a, one line each: landed (SHA), held (branch and
why), waiting on the owner.

Then give the **big picture** (owner, 2026-11-20: a standard part of every debrief), in plain
text with no tables, for a reader who will not open the logbook: what went well; what did not;
what the results mean for the ongoing development (which beliefs they confirm or overturn); and
the next step for each main Item and Pathway the Sitting touched. Lead each point with the
outcome, give numbers only where they carry the point, and keep the whole to about 300 words.
The same text is the logbook entry's `## Big picture` section, written at section 5 step 2 and
placed straight after `## Summary`.

Then compress the bags (lossless, verified per file before it replaces anything; it skips bags
younger than 24 h, so each debrief mops up the Sittings before it, and it refuses to run beside a
live recorder): `nice -n 15 python tools/bag_compress.py ~/Desktop/rosbags --replace`. Report its
TOTAL line; a `FAILED` line left its original untouched and is the owner's to hear about.

Offer the owner `/sitting-sheet <rig>` for the next Sitting (the Sitting index lists what waits) and nothing else.

Pinned by `tests/sim/test_sitting_debrief_protocol.py`: this file names every close-out step
(the flush call first, results read, derive, one owner confirmation, confirm, close, per-Item
merge, return to `main`, rebuild if `ros_ws` changed, `docs/records.md`, follow-ups filed, the
logbook entry, `mapkit gen`, the single-writer check, no force-push, the records first, the merge
through `tools/sitting_merge.sh`), and that it reads nothing from the Sitting index's tables. What the script does
(brought up to date, the base gate with `--waive c` running the suite itself, the gated tip only, the refusals) is
pinned by `tests/sim/test_sitting_merge.py` against temp repos; derive, confirm and close by
`tests/sim/test_mapkit_sheet.py`.
