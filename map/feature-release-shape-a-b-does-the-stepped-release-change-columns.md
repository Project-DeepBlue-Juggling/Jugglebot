---
id: FEAT-77
kind: feature
title: 'Release shape A/B: does the stepped release change Columns launch scatter'
status: complete
created: '2026-12-04'
updated: '2026-12-05T08:15:56Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
area: hand
blocked_by: []
links:
- 2026-12-04-release-shape-parameter
parent: learner-generalisation
filed_by: claude
---

Does the Hand's release shape change launch scatter? A retrospective bag study found vertical launch scatter about doubled after the stepped release (C-HAND-5) landed on 2026-11-02, but heavily confounded. This is the controlled A/B: step (default) against continuous, interleaved in one Sitting. The shape is the `trajectory_node` parameter `release_acc_step` (logbook 2026-12-04-release-shape-parameter, 2026-12-05-nomination-release-shape).

## Result of the 2026-12-05 Sitting

Flown standalone 2026-12-05 18:46 to 18:57 (bag `2026-12-05_18-46-35`, 11 goals, 50 fitted Throws per shape). Verdict: inconclusive. The pass criterion is not met and the Sitting was too small to decide it.

Variance ratio, continuous over step, scatter about each Attempt's own mean, F 95 % interval:

| Quantity | N step / continuous | Ratio | Interval |
|---|---|---|---|
| Vertical launch speed | 49 / 44 | 1.00 | 0.54 to 1.88 |
| Lateral launch speed x | 49 / 44 | 0.55 | 0.30 to 1.04 |
| Lateral launch speed y | 49 / 44 | 1.27 | 0.68 to 2.39 |
| Apex height | 53 / 53 | 0.85 | 0.47 to 1.57 |

- Vertical: no difference. The large gap in the retrospective study is not reproduced, so it was most likely that study's confound.
- Lateral x leans to the continuous shape (0.42 with drift removed, interval 0.21 to 0.86; 0.70 after the Platform correction, interval 0.36 to 1.38). Lateral y leans the other way.
- Lateral sd after the Platform correction: continuous 15 to 17 mm/s per axis; step 19.5 to 25 in x and 14 to 18 in y.
- Clean 20-Catch Attempts: step 1 of 4 that threw, continuous 2 of 4. Too few to compare.
- Hand in Columns: planned top 9.38 to 9.40 rev (step) and 10.14 to 10.15 rev (continuous); measured peak 9.43 to 9.47 and 10.18 to 10.23 rev. Highest reading of the Sitting 10.291 rev, on the Catch of a Feed.
- Hand current in Columns (12 Hz samples, a lower bound): step 25 to 38 A, continuous 37 to 41 A.
- A Hand SPINOUT ended one continuous Attempt at 18:53:08. The Hand stalled mid-stroke at 4.1 rev at the current limit, after a missed ball and a slow Throw. The longer stroke is not implicated; the cause is not found.
- To resolve a ratio of 0.5 needs about 4 to 5 clean 21-Throw Attempts per shape.

Decision (owner, 2026-12-05): the continuous shape is the launch default from now on (`release_acc_step` false in `jugglebot_launch.py`), and no dedicated A/B is re-flown. A wider comparison follows once more continuous-shape Attempts are in the bags. Analysis, per-Throw CSV and scripts: `temp/analysis/release-shape-ab-2026-12-05/` (gitignored).

The instructions below are kept as flown. Two things in them are now out of date: the planned Hand tops (see the result above), and Phase 5's return of the parameter to true.

## How to fly this standalone

Read this top to bottom once, then fly it. The Sitting compares two release shapes of the Hand: "A" and "B" below are the two arms, step (`release_acc_step` true, the default) and continuous (false); a coin decides which one is A. Six Columns Attempts run A B A B A B, about 20 Throws each, and every number the analysis needs is written down by you or already in the bag or the launch log.

Working point (owner, 2026-12-05): Columns, Sep. 125 mm, Dwell 0.27 s, Apex 0.95 m, 21 Throws per Attempt, pre-release hold 0 (the default). Terminal 1 runs the launch; Terminal 2 runs every other command. In both terminals, first type `D=$(date +%F)`.

### Phase 0: before power

Launch down, robot unpowered. A merge changed both ROS packages, so both are rebuilt.

```
cd ~/Desktop/Jugglebot && git fetch && git status -sb && git log --oneline -1
```

Expect `## main...origin/main` with nothing ahead or behind. Anything else: stop and tell a Session.

```
cd ~/Desktop/Jugglebot/ros_ws && source /opt/ros/foxy/setup.zsh && colcon build --packages-select jugglebot_interfaces jugglebot && source install/setup.zsh && cd ~/Desktop/Jugglebot
```

Expect `Summary: 2 packages finished`. Terminal 2 is the terminal that ran this line; keep it open for the whole Sitting. The full gate is owed before any hardware Sitting (11 to 15 minutes):

```
cd ~/Desktop/Jugglebot && flock /tmp/jugglebot-tests.lock ./run_tests.sh --full 2>&1 | tee temp/logs/gate_feat77_$D.log
```

Any failure: stop and tell a Session. Nothing below is flown on a red gate.

### Phase 1: bring-up and checks

Platform down on its stops, Cup empty, mocap on and tracking the robot base markers and Ball Butler's Base markers, 48 V drive power on, E-stop button released. Terminal 1:

```
cd ~/Desktop/Jugglebot/ros_ws && source /opt/ros/foxy/setup.zsh && source install/setup.zsh && ros2 launch jugglebot jugglebot_launch.py 2>&1 | tee -ia ~/Desktop/Jugglebot/temp/logs/launch_${D}_feat77.log
```

Homing starts by itself; wait for it to finish (7 axes homed, no Fault). Then, Terminal 2:

```
grep -n "BRIDGE_FW_CHECK\|PLATFORM_FW_CHECK\|Traceback" ~/Desktop/Jugglebot/temp/logs/launch_${D}_feat77.log
```

Expect BRIDGE_FW_CHECK OK and PLATFORM_FW_CHECK OK, no Traceback. A check that is not OK, Homing that does not finish, or a Traceback: Ctrl-C the launch, stop and tell a Session. Check the rebuilt interfaces took (Foxy has no `--once`, hence the timeout):

```
timeout 5 ros2 topic echo /trajectory/status | grep -m1 release_acc_step
ros2 param get /trajectory_node release_acc_step
```

The first must print `true` or `false`. Empty means a stale interfaces build: Ctrl-C the launch, rebuild both packages (Phase 0) and launch again. The second must read `Boolean value is: True`.

In the GUI State minimap hold LEVELLING (the Platform rises, levels, comes back down; no Fault), then hold ACTIVE:TRAJECTORY (Armed, no Fault). Then power Ball Butler, calibrate it as usual and load it for Columns. Reach into the Cup only while the Platform holds still in the Active pose. The full bring-up with its stop conditions is steps 3 to 9 of `map/sheets/2026-12-04-robot.yaml`.

Make the scratch Memory (one-Memory rule I-LEARN-1), with no Attempt running. It is one copy for both arms and Learner settings are unchanged:

```
python tools/memory_scratch.py feat77-$D
ros2 param set /skill_node plant_id feat77-$D
ros2 param get /skill_node plant_id
python tools/memory_scratch.py --list
```

Write down the row count `--list` shows for `feat77-$D`; the first goal's launch log line `learner: ...; rows N` must show the same N (Phase 3 checks it).

### Phase 2: rehearsal of both shapes (moves nothing)

Terminal 2. The planning service cannot move anything; each reply can take a minute. It plans the shape `trajectory_node` holds.

```
ros2 param set /trajectory_node release_acc_step true
ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"
ros2 param set /trajectory_node release_acc_step false
ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"
```

Both replies must read `success: True`. The continuous reply ends with `continuous release (release_acc_step=false)`; the step reply names no shape. Any refusal: write it down word for word, do not fly, and go to Phase 5 (a Stow if the Platform is up, then the launch down).

Flip the coin. Set the first arm now (`true` for step, `false` for continuous) and confirm it:

```
ros2 param set /trajectory_node release_acc_step <true-or-false>
ros2 param get /trajectory_node release_acc_step
```

Write down the coin result and which arm is A.

### Phase 3: the six Attempts

One block is one Attempt. Fly them in this order; the arm column is A or B as the coin decided.

| Attempt | arm | write down |
| --- | --- | --- |
| 1 | A | start and end time, Throws caught, peak readout, refusals |
| 2 | B | the same |
| 3 | A | the same |
| 4 | B | the same |
| 5 | A | the same |
| 6 | B | the same |

The bag does not record the shape and Memory rows carry no shape tag, so your notes are the only record of which arm each Attempt was; the launch log also prints `segment config: release_acc_step=<bool>` at every switch.

Per Attempt, in this order. Terminal 2 throughout. First, if this Attempt's arm differs from the one currently set (Attempt 1 is already set), switch, confirm, and wait a second (the status topic updates at 5 Hz):

```
ros2 param set /trajectory_node release_acc_step <true-or-false>
ros2 param get /trajectory_node release_acc_step
```

A refused switch (the node says it cannot change while a plan streams or a solve is in flight) means an Attempt is still finishing: wait, set it again. Then mark the start time and fly it, either from the GUI Juggle panel (Columns, Sep. 125, Apex 0.95, Dwell 0.27, Throws 21) or:

```
T0=$(date +%s); date
ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: columns, apex_m: 0.95, separation_mm: 125.0, dwell_s: 0.27, num_cycles: 21}" --feedback
```

The goal started too soon after a switch may be refused once with code RELEASE_ACC_STEP: just send the same goal again. Watch the GUI Hand chart during every continuous Attempt. A completed 21-Throw Attempt should read `COMPLETED (20/20 caught)` (wording carried from earlier Items, not re-checked); to stop one early cancel the goal (Ctrl-C of `send_goal`, or the GUI). On the first Attempt only, check the scratch Memory took:

```
grep "learner:" ~/Desktop/Jugglebot/temp/logs/launch_${D}_feat77.log | tail -1
```

Its `rows N` must equal the count you wrote down in Phase 1; a different count means the stack is not on the scratch Memory: stop and go to Phase 5.

When the Attempt has ended, read the Hand peak from the launch's own Hand capture (the current is sampled at about 4 Hz, so it is a lower bound; the GUI chart is the live view):

```
awk -F, -v t0=$T0 'NR>1&&$2>=t0{if($3=="telem"&&$5>p)p=$5;if($3=="diag"){a=($8<0?-$8:$8);if(a>q)q=a}}END{printf "peak pos %.3f rev, peak |iq| %.1f A\n",p,q}' $(ls -t ~/Desktop/Jugglebot/temp/hand_capture/*.csv|head -1)
```

Write down: arm, start and end clock time, Throws caught, the readout line, any refusal or abort code, and how warm the Hand motor is (checked the way you usually check it; these steps name no readout for it). Then refill Ball Butler while the Platform holds still, and go to the next Attempt.

Expected Hand tops at this working point, and what to do about them:

- Planned: step about 9.66 rev, continuous about 10.25 rev. Measured overshoot past the command was at most 0.07 rev in October and November bags, in either shape.
- Stop-and-look line for the continuous arm: a measured peak above 10.40 rev, or the Hand current at the 70 A limit at the top.
- The Hand's hard stop is at about 10.7 rev and touching it is not catastrophic (owner, 2026-12-05), so that line means stop and look, not emergency.
- On crossing it, fly no more continuous Attempts: finish the Attempt, hold IDLE and tell a Session.
- Fly the continuous arm at Apex 0.95 m only; it is refused above about 1.05 to 1.15 m on Hand acceleration.

### Phase 4: if something goes wrong

| What you see | What it means | What to do |
| --- | --- | --- |
| A rehearsal refusal | The planner refuses that shape at this working point | Write it down word for word; fly nothing; Phase 5 |
| `RELEASE_ACC_STEP` once, right after a switch | The goal read the shape before the 5 Hz status caught up | Send the same goal again |
| `RELEASE_ACC_STEP` again after a restart | The nominated and the installed shape differ | Stop; write it down; Phase 5 |
| `RELEASE_SHAPE_MIXED` | A splice would join two release shapes | Stop; write it down; Phase 5 |
| `param set` of the shape is refused | A plan is streaming or a solve is in flight | Wait for the Attempt to end; set it again |
| Hand MISSING_ESTIMATE or MAX_DEVIATION | The Hand's estimate or tracking failed | Hold IDLE; Phase 5; the Hand must be re-homed before it flies again |
| Peak above 10.40 rev or 70 A at the top | Continuous arm at the stop-and-look line | As Phase 3 says: fly no more continuous Attempts |
| Hand motor hot or sliding badly | The motor was overheated 2026-11-20 and slides roughly | Stop flying; Phase 5; do not fly on to finish the table |
| E-stop button pressed | Any Leg or Platform trouble | Re-home the Hand before any later launch flies it |

An aborted table is still a result: keep every Attempt's notes, do not repeat a refused one on a different arm to make the counts even.

### Phase 5: wrap-up

Terminal 2, between Attempts. The relaunch also restores both values, but do it now:

```
ros2 param set /trajectory_node release_acc_step true
ros2 param get /trajectory_node release_acc_step
ros2 param set /skill_node plant_id jugglebot
ros2 param get /skill_node plant_id
python tools/memory_scratch.py --list
```

Hold IDLE in the GUI State minimap and wait for the Stow to finish, with the E-stop button in reach and the Cup empty. Ctrl-C the launch in Terminal 1. Write down the bag name (the newest folder under `~/Desktop/rosbags`). The scratch Memory is discarded: its rows mix both shapes and carry no shape tag, so it is never merged back. Analysis is Claude's job at the debrief, per arm, with `tools/probes/release_settle_bag_probe.py` against your notes.

## Sitting

- setup: level, armed, bb-fed
- why: Does the release shape (stepped against continuous) change Columns launch scatter at Apex 0.95 m with the hold and the Learner identical in both arms?
- do:
  - Fly the body section "How to fly this standalone" from Phase 1 to Phase 5 (Phase 0, the build and the full gate, runs before power).
  - Rehearse both shapes with `skills/nominate` (the continuous reply must name `release_acc_step=false`), make the scratch Memory and point `plant_id` at it.
  - Flip a coin for arm A, then fly six Columns Attempts A B A B A B (Throws 21, about 60 Throws per arm) at Apex 0.95 m, switching `release_acc_step` between Attempts only.
  - Read the Hand peak after every Attempt and stop flying the continuous arm if it exceeds 10.40 rev or the Hand current sits at the 70 A limit at the top.
  - Afterwards set `release_acc_step` true and `plant_id` back to jugglebot, hold IDLE for the Stow and take the launch down.
  - Abort on any rehearsal refusal, Hand MISSING_ESTIMATE or MAX_DEVIATION, RELEASE_SHAPE_MIXED, a repeated RELEASE_ACC_STEP refusal, or Hand motor temperature concern.
- pass: Shape matters if the vertical launch-speed variance, continuous over step, is at most 0.5 with a 95 % interval excluding 1; lateral variance per axis reported against the same rule. Analyse each arm with tools/probes/release_settle_bag_probe.py, scatter about each block's own mean.
- record: Coin result and block order, each Attempt's arm, times and Throw count, every refusal or abort code, the bag names, the Hand peak readout of every Attempt, how warm the Hand motor is after each Attempt, the scratch Memory path (discarded).
- minutes: 80

## Sitting result (2026-12-05 18:57)

- verdict: inconclusive
- notes: Flown standalone. Vertical launch-speed variance ratio, continuous over step, 1.00 (interval 0.54 to 1.88, N 49 / 44), so the criterion is not met and not decidable. Detail in the body section "Result of the 2026-12-05 Sitting".

## Progress

- 2026-12-05: Sitting flown 2026-12-05, inconclusive; owner made the continuous shape the launch default and will compare again with more data.
