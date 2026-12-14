---
description: Build one ordered, step-by-step Sitting sheet for a rig from every open Item's ## Sitting section, check it against the Items, and publish it to the map app's Next Sitting page. Invoke just before a Sitting with /sitting-sheet <robot|bench-leg|bench-hand> [<date>].
---

# Sitting sheet

The operator runs this just before powering up. It produces one page, stepped through from top to
bottom by someone who has **not read ahead**. Anything a step needs must come before it.

**The sheet is short, and `sheet check` enforces it** (owner, 2026-12-15: the sheet of 2026-12-14
was 13,800 words, 38% of them stop conditions the operator had never read, and its commands were
lost among read-backs never run). The standing rules and the one stand-down sequence are pinned
above every card, so no step repeats them. A step holds only what the operator does, what they
should see, and what only their eyes and ears can record. Write every sheet from the Items and
this file; never start from the previous sheet (that is how setup lines piled up).

Arguments: `$ARGUMENTS` = `<rig>` (`robot` includes Ball Butler) and an optional `<date>`
(default today, local).

## 1. Read

1. `git fetch && git status -sb`. A dirty tree you didn't make, or `origin/main` ahead: stop and
   say what you see. Work in a scratch worktree of `origin/main` and push `HEAD:main`.
2. `python -m mapkit sheet scope <rig>` lists the Items in scope with their `do:` steps numbered,
   and `python -m mapkit sheet next-name <date> <rig>` gives the file name. The sheet is
   `map/sheets/<name>.yaml`. A sheet that has results is never overwritten; `next-name` moves on.

## 2. Check what the Items can't know

An Item's `## Sitting` section was written when it was filed. Before copying from it, compare:

- **Firmware**: `EXPECTED_BRIDGE_FW_VERSION` in `teensy_link/rpc_args.py` against any version a row
  names. The sheet states the real one as `can-bridge v<N>`, and says so when the row disagrees; the
  check fails on any other `can-bridge v<N>`, and the app re-runs it on every load, so a flash after
  the sheet was written shows as a stale-sheet banner.
- **Rebuild**: `git log` on `ros_ws/` against the install tree's time, and the latest
  `docs/night-shift/` report. A `branch:` means the candidate branch
  (`tools/night_shift_candidate.sh --date <date> --push`), then a checkout and a build.
- **Field values**: GUI values (Pattern, Sep., Apex, Dwell, Throws) as the Item gives them, and
  checked against the latest launch log's dispatch line. Never typed from memory.
- **Physical changes** since the last Sitting that make a rule or a step's `stop_if` necessary (the last
  debrief, open Items on the same mechanism).

## 2a. What goes on the sheet, and what does not

- **`rules:` and `abort:`** open every sheet. Copy the robot block below and change it only for a
  reason this Sitting has (a new open hazard gets a rule; a closed one loses its rule). At most 10
  rules of 35 words. A bench rig keeps the rules that apply to it.

  ```yaml
  rules:
  - Stand clear, with the E-stop button in reach, before Enter on the launch, the Level hold and the Activate hold.
  - 'LEG DROP (one Leg out, the others holding): support the Platform and press the E-stop button. No Ctrl-C, no Clear Errors. Then re-home from Stow, Level, Activate and carry on. A second drop: ABORT.'
  - Never Home with the Platform up at the Active pose. Re-home from Stow after any E-stop button press, Hand SPINOUT or Hand MISSING_ESTIMATE.
  - 'Core-bus Fault, LEG_CURRENT_IMBALANCE, or the Platform comes down by itself: stay clear, do not clear it, do not Activate again. ABORT.'
  - Ctrl-C a goal only in Terminal 2. Hands off the Hand, the Cup and the Platform while Armed.
  - Before Activate the GUI Hand position reads between -0.12 and 0.02 rev; stay clear for 15 s after (BUG-194).
  abort: 'ABORT = Ctrl-C the goal (Terminal 2) > GUI hold IDLE until the Platform is down > Ctrl-C the launch (Terminal 1) > Ball Butler off, Cup empty > step N (back to main and rebuild) > tell a Session.'
  ```

  In `abort:` write the teardown step's real number for "step N" (drop that part when no branch
  was checked out).

  The Leg drop rule is the owner's decision of 2026-12-15 (recover in the launch; a second drop
  ends the Sitting). The BUG-194 rule goes when BUG-194 closes.
- **`stop_if` is optional.** Write one only when it changes the operator's next physical action or
  the step order ("count above 0: no more Columns, go to step 5"), in at most 40 words, and say
  ABORT for the stand-down. It always names where to go next: "go to step N" or ABORT, never
  "end this step". Anything the rules already cover is not repeated, in a `stop_if` or in an
  action's text (the start-up card's Activate line does not restate the Hand window). A held branch's
  first flight, or an Item with an unflown safety path, always gets a `stop_if` naming what ends it. "Tell a Session" and
  "do steps N and M" live in `abort:` only; the check refuses them in a step.
- **Fly from the GUI.** A goal the Juggle panel can send is a `where: GUI` action whose `text` gives
  the panel's fields, with the terminal command in `fallback:` (the app shows it as a small copy
  button, for a day the GUI fails). A `command:` is for what only a terminal can do.
- **Attempt and Throw counts read "at least N"**: the operator treats them as minimums.
- **No read-backs.** No `ros2 param get`, whether confirming a launch default or following a set;
  no `/link_status` dump, `live_session` or `systemctl` check; no greps of the launch log for
  lines the launch itself would refuse on. The checks that stay: the `HAND_LIMIT_C2` count after
  Columns Attempts (one line, while the Hand change is unflown at volume), the Hand position
  glance in the rules, and the build grep only when `jugglebot_interfaces` changed on the branch.
  Add another only with the failure it once caught named in this file.
- **`after:` holds every `do:` step an agent can do once the Sitting is over**: a count, a grep, a
  read of a value the launch log or the bag already holds, a comparison between Attempts. Such a
  step is never on a card. `{item: BUG-1, do: [2], how: one line saying what the debrief reads}`;
  `/sitting-debrief` carries them out. A step stays on a card only if it needs hands, eyes or ears
  at the robot, or changes what is flown next. When an Item's `do:` is mostly such steps, also
  trim its `## Sitting` section in the same commit so the next sheet starts clean.
- **`record:` asks only for what the logs and the bag cannot know** (how it sounded, what the Ball
  did in the Cup, where the operator stood). Never clock times, counts, end codes or the bag
  directory: the debrief derives those.
- **One start-up card.** Checkout and build, launch and Homing, Level, the rehearsal and Activate
  are ONE `setup` step with `new_launch: true`, `from: []`, and one action per sub-step, each with
  a `label:` (Before, Build, Launch, Level, Rehearse, Activate). Ball Butler needs no step of its
  own: it calibrates itself when powered with mocap up (FEAT-88), so "power Ball Butler on and
  feed it" is one Hands line on the first step that needs `bb-fed`.
- **Word caps** (`mapkit/sheet.py` `WORD_CAPS`): title 16, see 30, stop_if 40, record 25, an
  action's text 50. Rationale and history belong in the Item, not on the card.

## 3. Order the steps

**The prerequisite chain, in this order, in every launch: Boot > Home > Level > Activate > goal.**
The operator does not read ahead, so no step may need a state a later step creates.

- **Launch and Homing** come first; a launch step ends `launched` only once Homing has finished.
- **Level before anything that plans or flies a Pattern.** The skill executor refuses every
  dispatch with `REJECTED_NOT_LEVELLED` until this launch has a levelling offset. Put the Level
  step straight after the launch's own checks, before rehearsals, parameters and Activate.
- **Activate (and TRAJECTORY mode) before any Juggle goal.** `python -m mapkit sheet check` fails a
  step that sends `send_goal /jugglebot/juggle` unless it starts from `launched, level, armed`.
- **A dress rehearsal is `/skills/nominate`, never a goal.** One call per Pattern and setting:
  `ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: '<pattern>,apex_m=..,separation_mm=..,dwell_s=..[,apex_m_ball2=..][,columns_angle_deg=..]'}"`.
  It plans the Pattern at the live Sitting limits, lists every refusal at once, and cannot move
  anything; the extra keys replace `ros2 param set` for that call. A Juggle goal is NOT a
  rehearsal: with the Cup empty and Ball Butler off it is still accepted once the Platform is
  Active, the Platform does its pre-level move and the Hand homes (2026-11-10: a sheet called
  three such goals rehearsals and put them before Level). If an Item's row rehearses with a goal,
  fix the Item's `## Sitting` section in the same commit. Most Patterns nominate with the launch
  up and homed; `columns_turned` does not: it picks the fed Site by Ball Butler's position, so
  mocap must be tracking the robot base markers and Ball Butler's Base markers (Ball Butler may
  be unpowered). Its `see:` says that a `Ball Butler's position is unknown` reply means
  bring mocap up on both and call again, never skip the Pattern (unpowered probe, 2026-11-10).
- **One rehearsal per launch**: the start-up card's Rehearse sub-step, between Level and Activate,
  with one nominate call per Pattern and setting this sheet actually flies and no others.

1. **Launches first.** Group by what forces a new launch: launch arguments, the branch, a drive
   setting changed launch-down. A new launch is its own step with `new_launch: true` (the first launch is the start-up card of section 2a).
2. **Before arming, then armed.** The rehearsal and anything marked "do NOT arm" come after
   Level and before Activate. The launch's `auto_arm` arms on entering Active.
3. **Highest priority earliest** within what the launches allow. The sheet is the only ordering
   authority: `docs/runbook.md` is an index (rows by priority then ID) and `mapkit/sheet.py` has no
   ordering input, so nothing orders a sheet but this step. A `first:` key in an Item's section is
   parsed and ignored by mapkit; read it as the Item's author's hint, and order by the dependency it
   names. Dependencies between rows win ("right after IDEA-10, same settings").
4. **Isolate what would contaminate others**: a `plant_id` keeps a row's Throws out of another
   row's Memory, so put the plant back before the next row, even when the Item forgets to say so.
   No restore step is needed when the very next step ends the launch: every launch starts
   `plant_id` at `jugglebot` (`skill_node.py` declares it, nothing persists it; owner question 2026-11-20).
   A trial on one drive or a diagnostic launch flag goes last or gets its own launch.
5. **Merge only what is the same action.** The same goal with the same fields serving two Items is
   one step naming both. Never merge steps that merely look alike.
6. **Every parameter set gets its restore**, as the last action of the step that needed it when
   the next step does not, else as its own `restore` step. Teardown is one step: IDLE, Ctrl-C,
   Cup empty, back to main and rebuild when a branch was checked out.

## 4. Write each step

`map/sheets/<name>.yaml`:

```yaml
schema: 1
date: "2026-11-10"
rig: robot
rules: [...]             # section 2a; shown once, pinned above the cards
abort: 'ABORT = ...'     # section 2a
omitted:                 # an Item, or some of its do steps, deliberately left off (one short reason)
  - {item: BUG-1, do: [2], reason: why}   # leave out do: to omit the whole Item
after:                   # do steps the debrief does from the logs and the bag; never on a card
  - {item: BUG-2, do: [1], how: Count the lost service replies in the launch log.}
steps:
  - n: 1                 # 1, 2, 3... no gaps
    kind: run            # setup | run | restore
    title: Short imperative title
    new_launch: true     # only on a step that starts a launch; its actions must hold the ros2 launch command
    from: [launched, level]   # state words: launched level tilt armed bb-fed bridge-cycled
    to: [launched, level]     # must equal the next step's from; the last step must not be armed
    actions:                  # an action may carry label: (a sub-step heading on the start-up card)
      - {where: Terminal 2, command: ros2 param set /skill_node x 1.0}
      - where: GUI
        text: "Juggle panel: Columns, Sep. 125, Apex 0.95, Dwell 0.27, Throws 21."
        fallback: 'ros2 action send_goal /jugglebot/juggle ... --feedback'   # the same goal, for a day the GUI fails
    see: One line, what the operator should see.
    stop_if: Optional. Only what changes the next action or the step order.
    record: Optional. Only what the logs and the bag cannot know.
    serves:
      - {item: IDEA-10, do: [1, 2], pass: true}
```

- `where` names one place: `Terminal 1` (the launch), `Terminal 2` (parameters, goals), `GUI`,
  `Hands`. The first use of Terminal 2 (the start-up card) shows its full `source` line, and any working directory a
  later command relies on is established by an earlier step.
- **Commands run in the operator's zsh from any working directory.** Source `setup.zsh`, never
  `setup.bash` (zsh has no `BASH_SOURCE`, so colcon's chain looks for `local_setup.sh` in the
  working directory and prints "no such file"): `source /opt/ros/foxy/setup.zsh && source
  install/setup.zsh`. A `tee` log path is absolute (`~/Desktop/Jugglebot/temp/logs/launch_<date>_<n>.log`),
  never `../temp/logs/...`: Terminal 2 and the shell after a `cd` are not where the launch step's
  author assumed (2026-11-13: launches 3 and 4 lost their logs). `sheet check` fails both.
- `serves[].do` cites the Item's `do:` numbers, so a step that serves no Item's `do:` has
  `serves: []` (a build, a Level, a teardown). A `run` step serves at least one Item.
- `pass: true` goes on exactly one `run` step per Item: the last flown step that decides its
  criterion. The app shows the Item's own `pass:` there and records notes only (done, problem, skipped); the verdict is derived at the debrief from the logs against that `pass:`.
  Its `from` must include the Item's `setup:` words, unless that serve carries `setup_waived: <why>`
  (an Item judging what a relaunch restores reads it before the new launch re-establishes the state).
- Never invent a command. Quote the Item's, with `<date>` filled in (a goal's command goes in
  `fallback:` under its GUI line; the check reads it there). `reorder: <why>` on a `serves`
  entry is for an Item whose `do:` states a precondition after the steps it governs.
- `optional` isn't written: the app marks a step optional when every Item it serves is priority low.

## 5. Check, read, publish

1. `python -m mapkit sheet check map/sheets/<name>.yaml` until it prints `sheet check: OK`.
2. One fresh `model: sonnet` agent reads the sheet cold, given only the sheet and the
   `sheet scope` output: walk it tracking parameters, ball, Ball Butler, launch and checkout, and
   name any step needing something not established before it, any value changed from its Item,
   anything misreadable, any safety-relevant stop the rules and the step both miss, and any line
   the operator would skip (it is cut, not kept). Fix what it finds and re-run the check.
3. Run `python -m mapkit gen` (a new sheet changes the "On a sheet" column of `docs/runbook.md`), then commit
   `map/sheets/<name>.yaml` and the regenerated `docs/runbook.md` as `map: Sitting sheet <name>`, no trailer, push `HEAD:main`,
   then in one short message give the operator: the lines printed by `python tools/sitting_times.py estimate --sheet <name>` (the data-based total beside the hand-written total: the hand-written total times the median ratio of wall time to hand-written total over the Sittings recorded in `docs/sitting-times.csv`, with a per-launch cross-check and a note when the two disagree), the page
   (`http://192.168.20.34:8765`, Next Sitting), the step count and launches, the Items covered,
   anything `omitted` with its reason, how many steps were left to the debrief (`after:`), each place a row disagreed with reality, and how to close out
   (`/sitting-debrief <date>`).

Nothing here powers hardware. The operator runs every motion command.
