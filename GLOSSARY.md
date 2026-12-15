# Jugglebot

The shared language of the Jugglebot project: a Stewart-platform robot that throws and catches balls, the machines around it, and the way work on it is organised. This file is a glossary and nothing else — use these terms, and not the words listed under _Avoid_, in code, plans, logbook entries and issues.

## Language

### The machine

**Jugglebot**:
The whole robot: the Stewart platform, the Hand, and the electronics that drive them.
_Avoid_: "the platform" for the whole robot

**Stewart platform**:
The six-Leg parallel mechanism that positions and tilts the Platform. Used only when the mechanism itself is the subject.

**Platform**:
The moving top plate of the Stewart platform, and the coordinate frame fixed to it.
_Avoid_: Platform for the robot as a whole; Platform for the Platform Teensy

**Leg**:
One of the six linear actuators of the Stewart platform, indexed 0–5. The Hand is never a Leg.
_Avoid_: strut, actuator (for a specific Leg)

**Hand**:
The seventh actuated axis: a linear stroke, carried on the Platform, that throws and catches the ball.
_Avoid_: leg 6, seventh leg

**Cup**:
The part of the Hand that holds the ball. The Hand is one monolithic object; the Cup is its ball-holding end, not a separate part.
_Avoid_: cone

**Cone**:
The catching cone: a removable, sensorized catching attachment with its own electronics. Never a word for the Cup.

**Axis 6**:
The Hand's index on the wire and in firmware. Valid only in protocol and firmware contexts; everywhere else it is the Hand.

**Ball Butler (BB)**:
The separate ball-feeding machine that throws balls to Jugglebot.
_Avoid_: butler, feeder

**Lane**:
One streamed command channel in the can-bridge: the legs' lane or the Hand's lane, each fed Knots by the emitter. A lane-latch is the firmware holding a lane after a refusal, cleared by lane recovery.
_Avoid_: channel, stream (for the per-group lane)

**Robot frame**:
The Mocap-measured pose of Jugglebot's base in the world frame, fitted from marker positions (the robot frame fit) and re-fitted when the robot is moved (a robot frame move). An Attempt is refused while it is settling.
_Avoid_: base frame

**Wave**:
The Freefly Wave camera on CAN3 (ADR 0014). Never a unit of work: a plan has Phases and Rungs and nothing below them.
_Avoid_: wave (for a batch of implementation units), "wave N unit X"

### Electronics and links

**can-bridge**:
The Teensy 4.1 that owns all CAN traffic to the motor controllers and streams motion to them; the Leg-path safety authority. "The bridge", unqualified, means this board and nothing else. Its Jetson-side counterpart is always written `teensy_bridge_node`, and rosbridge (the GUI's websocket) is unrelated.
_Avoid_: can-hub, canhub, "the Teensy" (there are two)

**Platform Teensy**:
The Teensy 4.0 mounted on the robot. Always written in full.
_Avoid_: Platform (alone), "the Teensy"

### States and poses

**Idle**:
An axis whose motor is unpowered and free to move.

**Closed-loop**:
An axis whose motor controller is actively holding or tracking a position.
_Avoid_: armed (for a motor controller)

**Homing**:
The power-up procedure that finds an axis's zero. "Home" is never a pose.
_Avoid_: home pose, "at home"

**Stow**:
The Platform's lowered rest pose, with every axis Idle; also the origin of the planning frame.
_Avoid_: home

**Active**:
The state reached by the operator's ACTIVATE: the Legs Closed-loop and holding the Active pose.

**Active pose**:
The raised pose the Platform holds once Active, from which every Attempt starts.
_Avoid_: home, operating pose

**Park**:
The Hand at the bottom of its stroke (the ACTIVATE park also lowers the Platform, I-PLAN-8).

**Armed**:
Streaming motion to the motors is permitted. Armed means this and nothing else.
_Avoid_: armed for the Guard (it is enabled), armed for a motor controller (it is Closed-loop)

**Tilt**:
Any inclination of the Platform.

**Level**:
The Platform's normal aligned with gravity — not with the base.
_Avoid_: level for "parallel to the base"

**Tilt map**:
The measured calibration of the Platform's Tilt error across its workspace, used to make it Level.

**Banking**:
Tilt commanded on purpose so the Cup meets or releases the ball along the right axis.
_Avoid_: tilt (when Banking is meant)

### Safety

**Guard**:
The can-bridge's protective layer; the only safety authority on the Leg path. `motor_guard` is a different thing and is always named by its filename.
_Avoid_: "the guard" for `motor_guard`, safety layer

**Soft E-stop**:
A latched stop raised in software by the Guard, cleared only by an explicit operator command.
_Avoid_: guard E-STOP, bare "E-STOP"

**E-stop button**:
The operator's physical emergency stop, independent of all software.
_Avoid_: bare "E-STOP"

**Watchdog**:
One of the Guard's liveness detectors. Some raise a Soft E-stop; others only suppress output until the signal returns.

**Fault**:
Any abnormal state the can-bridge reports, latched or not. Every Soft E-stop is a Fault; not every Fault is a Soft E-stop.

### Juggling

**Throw**:
Any release of a ball into flight, by the Hand or by Ball Butler. In capitals, THROW is a Skill kind.
_Avoid_: toss, self-toss (say self-throw)

**Feed**:
A Throw by Ball Butler to Jugglebot.
_Avoid_: reload

**Lob**:
A Throw by the Partner to Jugglebot.

**Partner**:
The human who exchanges balls with Jugglebot.
_Avoid_: owner, human (when the role is meant)

**Partner point**:
The point where the Partner's hand releases and receives the ball, as the robot estimates it. A Throw back aims at it, or toward it when it is out of reach.
_Avoid_: hand point

**Catch**:
The Cup receiving a ball in flight. In capitals, CATCH is a Skill kind.

**Site**:
A named position of the Cup opening at which balls are thrown and caught.
_Avoid_: catch pose, catch position

**Landing**:
The arrival of a ball at the catch plane — where, when and how fast — whether predicted or observed. A Landing belongs to the ball; a Site belongs to the robot.
_Avoid_: catch pose

**Apex**:
The peak height of a ball's flight above the catch plane.
_Avoid_: height, throw height

**Dwell**:
The time a ball spends in the Cup between being caught and being thrown.

**Beat (β)**:
The interval between consecutive Throws of a Pattern, whichever Sites they leave from.
_Avoid_: cycle, period (for the rhythm)

**Pattern**:
A juggling arrangement — its Sites, Apex and Beat — from which a Schedule is compiled.

**Columns**:
The two-ball, one-Hand Pattern in which vertical Throws alternate between two Sites.

### Skills and motion

**Skill**:
The atomic unit of a Schedule: one THROW, CATCH or REST, of a given ball, at a given Site, at an absolute time.
_Avoid_: primitive, action

**REST**:
The Skill kind that brings the robot to rest at a Site. Every Attempt opens with one and normally ends with one (not with `level_on_end=False`, nor the end codes that skip the decay).

**Schedule**:
The list of Skills, at absolute wall-clock times, that realises a Pattern. A Schedule never delays a Skill's absolute time (the closing level REST may be dispatched later, I-PLAN-9).
_Avoid_: plan (for a Schedule — a plan is a document of intended work), trajectory, sequence

**Segment**:
The planned motion, across the six Legs and the Hand, that realises one Skill. Every Segment ends at rest.
_Avoid_: trajectory, cycle

**Knot**:
One point of a Segment at which the full state of every axis is pinned.
_Avoid_: waypoint, sample, keyframe

**Splice**:
The join of a new Segment onto the motion already being streamed, at a future Knot.

**Admissible box**:
The pre-computed bound on a Skill's command inside which every Segment is known to be feasible.
_Avoid_: feasibility box, bare "box"

**Feasibility gate**:
The check that a candidate Segment respects every limit of the machine.
_Avoid_: bare "gate"

**Sitting limits**:
The velocity, acceleration and jerk limits in force for the current Sitting.
_Avoid_: session limits

**Braking knot**:
A Knot of a CATCH Segment after touch-down while the Cup decelerates to the end of the catch stroke. The seating-cone check exempts braking knots; the seating-floor check does not.
_Avoid_: catch_k+1 (as a name)

**Carry**:
The motion of the Cup between a Catch and the next Throw while it holds the ball, within the Dwell.

**Capture move**:
The approach part of a CATCH Segment that reaches the Landing and takes the ball, including any re-aim when the Platform is already tilted off the new Landing.

**Catch plane**:
The fixed horizontal reference height (configured; 830 mm today) at which a Landing is defined and Apex is measured. Not the Platform's height.

**Hop**:
A one-ball Pattern in which the Hand throws from one Site and catches at the other, so the Cup crosses between Sites once per Throw. A Holding start opens with a Hop.
_Avoid_: transit (for the whole pattern)

**Empty start**:
The opening of a fed Attempt whose Cup is empty: Ball Butler's Feed of Ball 1 comes first. Named for the state of the Hand as the Attempt begins.
_Avoid_: feed entry

**Holding start**:
The opening of a fed Attempt whose Cup already holds Ball 1: the Hand throws it to the other Site as a Hop while Ball Butler feeds Ball 2. Named for the state of the Hand as the Attempt begins.
_Avoid_: hop entry

**Oval**:
The Pattern in which each caught ball is carried back in the Cup to the throw Site inside the Dwell and thrown again; the first Pattern where the Cup translates while loaded. Columns carries nothing.

**Ball 1, Ball 2**:
Balls are numbered in the order Jugglebot's Hand first throws them: Ball 1 is in the Hand at the start, Ball 2 is fed or waits at the second Site. Operator-facing text uses these names; code prose may keep ball A / ball B for the same ids.
_Avoid_: ball A, ball B (in operator-facing text)

**Handoff lead**:
How early, in Knots, a Skill is dispatched ahead of its absolute time so the planner has solve budget to Splice it onto the Segment still streaming. A first-dispatch budget only.

**Fresh-origin**:
A Segment that opens from rest with no preceding Segment to Splice onto, so its origin is chosen at dispatch and its solve budget is a lead rather than a splice Knot.

### Ball tracking

**Mocap**:
The motion-capture system that reports marker positions. QTM names the vendor software only.

**Tracker**:
The estimator that turns Mocap markers into ball flights and their Landings.
_Avoid_: mocap, QTM (for the estimator)

**Fit**:
The ballistic fit to one observed flight, and the Landing it yields; the trusted landing estimate once it has converged.

### Learning

**Learner**:
The memory-based method that corrects each Throw's command from the outcomes of past Throws.
_Avoid_: ILC

**Memory**:
The Learner's store of past Throws: what was commanded and what landed.

### Tooling

**Emit gap**:
The interval between consecutive Knot emissions to the can-bridge, nominal 25 ms at 40 Hz, published as `max_emit_gap_ms`. A large gap means the emitter stalled.

### Process

**Sitting**:
One continuous powered period at the robot, with the operator present.
_Avoid_: session, run

**Attempt**:
One execution of a Schedule, from its opening REST to its ending REST. A Sitting holds many Attempts.
_Avoid_: run, trial

**Session**:
One Claude Code conversation. Never used for time at the robot.

**Rung**:
A step of a plan that closes only on a hardware acceptance criterion met at a Sitting.
_Avoid_: phase (for a hardware-gated step)

**Phase**:
A step of a plan that closes without a Sitting.

**Rung gate**:
The acceptance criterion that closes a Rung.
_Avoid_: bare "gate"

**Suite gate**:
The test run that must pass before a commit.
_Avoid_: bare "gate", "the tests"

**Ladder**:
A graduated sweep of test points flown within one Sitting (an Apex ladder). Rungs are not the steps of a Ladder.

**Runbook**:
The written, step-by-step procedure an operator follows at a Sitting. For a Sitting on a rig it is that rig's Sitting sheet.
_Avoid_: runsheet, script

**Sitting sheet**:
The ordered, step-by-step sheet for one rig, built from the `## Sitting` sections of the open hardware Items. It is the only ordering authority at a Sitting: the operator flies from it and saves notes on it, and verdicts are derived at the debrief.
_Avoid_: runsheet, checklist

**Night Shift**:
The unattended Claude Code run on the Jetson after the nightly suite, in its own clone, that works every open Item it can finish alone, merges only through the merge gate, holds the rest on `night-shift/<date>-<ID>` branches and commits one report. Never a Sitting and never a Session: nobody is present.
_Avoid_: nightly (that is the 02:00 test suite), cron job, bot

**Sitting index**:
The generated page that lists, per rig, the hardware Items waiting for a Sitting. It orders nothing and holds no steps; the Sitting sheet does.
_Avoid_: Next Sitting Runbook, runsheet, sitting list, hardware backlog

### Project map

**Pathway**:
A named line of work with a stated Destination, grouping plans and usually owning a branch. Every Pathway has a Destination; a Pathway whose Destination is met is closed.
_Avoid_: arc, track, epic, theme

**Destination**:
The one-line statement of where a Pathway leads; met or not met, never partly.
_Avoid_: goal, objective, vision

**Item**:
One file in `map/`: a Pathway, Idea, Feature, Bug or Ticket. Plans are not Items; they are read in place from `plans/`.
_Avoid_: task, card

**Kind**:
Which of the five an Item is: Pathway, Idea, Feature, Bug or Ticket. It never changes, and it sets the Item ID's prefix.
_Avoid_: type (a Ticket's type is a different thing)

**Item ID**:
An Item's short name: its Kind's prefix and a number, such as `BUG-12`, `FEAT-7`, `IDEA-3`, `PWAY-2` or `TKT-31`. Each Kind counts its own Items, so `BUG-12` and `FEAT-12` are different Items and a number alone names nothing. It is given when the Item is filed and never reused, and changes only before the Item is published, or to repair a duplicate. Plans, Steps and logbook entries have none.
_Avoid_: ticket number, issue number (for an Item ID; a GitHub Issue's own #n is a different thing); `JB-<n>` (the retired global form)

**Inbox**:
The Items whose status is `inbox`: filed and not yet triaged. Triage means leaving the inbox, independently of whether the Item is attached to a Pathway.
_Avoid_: backlog (for untriaged work), queue

**Idea**:
An intake Item with no Pathway and no Destination required; promotable to a plan under a Pathway, or to a new Pathway once it has a Destination.

**Feature**:
An intake Item asking for behaviour the robot or its tooling does not have.
_Avoid_: enhancement, story

**Bug**:
An intake Item recording behaviour that is wrong, with where it was seen.
_Avoid_: issue (for a defect), defect (in Item titles)

**Ticket**:
A unit of work or a decision attached to another Item. A wayfinder Ticket sits under a Pathway and is of type research, prototype, grilling or task, claimed by adding an owner and resolved by an appended Answer. A question Ticket sits under the Bug, Feature or Idea it blocks and waits for the owner's Answer.

**Step**:
One entry of a plan's `steps:` list: a Phase or a Rung. Where a Step closes decides which: a Rung closes on a hardware criterion at a Sitting, a Phase closes without one.
_Avoid_: phase (as the generic word), stage, milestone

**Reference document**:
A normative procedure kept beside the plans but never scheduled (e.g. the leg-gain tuning methodology). `kind: reference` in its frontmatter.
