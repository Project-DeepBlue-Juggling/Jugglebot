# Pattern catalogue

Every juggling Pattern Jugglebot flies, aims at or has on the table carries a catalogue ID **JP-n** (owner decision 2026-10-30). The ID is the handle for conversation, runbooks, plans and map items; the **machine label** is the identifier the code, the nomination and [the records ledger](records.md) use, and the two never substitute for each other. Rules:

- A JP number is allocated once and never reused or renumbered, even if the Pattern is dropped.
- A Pattern with several machine labels (one ball, fed, phantom) keeps ONE JP number; the labels are listed.
- **Status** is one of *flown* (a records row exists), *destination* (a Pathway's goal), *idea* (a map item), *unfiled* (noted here, no item).
- New Patterns are added here with the next number; the ID goes in the map item's title.

Terms are the glossary's: Site, Apex, Dwell, Beat, Hand, Cup, Columns, Hop, Oval, Ball 1 and Ball 2 ([glossary](glossary.md)).

## One ball

| ID | Name | Machine label | Sites | What moves | Status | Where |
|---|---|---|---|---|---|---|
| JP-1 | Self-throw | `self_toss` | 1 | nothing: throw and catch at one Site | flown | [records](records.md) |
| JP-2 | Hop | `hop` | 2 | the Cup crosses between the Sites once per throw; also the opener of a fed Columns Attempt | flown | [records](records.md) |
| JP-3 | Columns, one ball | `columns_1ball`, `columns_1ball_fed` | 2 | the two-ball Columns motion with one ball real and one phantom | flown | [records](records.md) |
| JP-4 | Oval, one ball | `oval_1ball`, `oval_1ball_fed` | 2 | the caught ball is carried back in the Cup to the throw Site inside the Dwell | flown | [records](records.md) |
| JP-5 | Polygon walk | - | N | one ball hops around N Sites; the smallest Pattern whose Site changes every Beat | flown | [IDEA-9](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-5-polygon-walk-one-ball-n-sites-the-cheapest-way-to-land.md) |
| JP-6 | Magazine throw | `magazine` | 1 | a hand-only rest-to-rest throw at a configured target (a human's hand included); the Platform is stationary | flown | [magazine_throw.py](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/ros_ws/src/jugglebot/jugglebot/motion/skills/magazine_throw.py) |

## Two balls, one Hand

All two-ball one-Hand Patterns share one timing identity: throws alternate every Beat, each ball's flight plus Dwell is two Beats, and the Cup is empty for half of their difference. With the empty-transit floor near 0.30 s, the Dwell floor near 0.27 s and the Hand's post-release brake capping the Apex near 1.05 m, every one of them lives at an Apex of 0.93 to 1.05 m and a Beat near 0.6 s; they differ only in where the Sites are and whether a ball is carried or aimed.

| ID | Name | Machine label | Sites | What moves | Status | Where |
|---|---|---|---|---|---|---|
| JP-7 | Columns | `columns` | 2 | vertical throws alternate between two fixed Sites | flown | [records](records.md) |
| JP-8 | Oval | - | 2 | each ball is caught at one Site and carried to the other inside the Dwell | destination | [two-ball-oval plan](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/plans/active/two-ball-oval.md) |
| JP-9 | High-low columns | `columns_highlow` | 2 | Columns with Ball 1 at Apex 1.05 m and Ball 2 at 0.95 m; the low ball holds longer | idea | [IDEA-10](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-9-high-low-columns-ball-1-at-apex-1-05-m-ball-2-at-0-95-m.md) |
| JP-10 | Turned columns | `columns_turned` | 2 | Columns with the Site pair at a fixed angle about +z (pose planner only) | flown | [IDEA-11](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-10-turned-columns-the-columns-pair-at-fixed-angles-about.md) |
| JP-11 | Rotating columns | `columns_rotating` | 2 per Beat | the Site pair turns a few degrees every Beat | idea | [IDEA-12](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-11-rotating-columns-the-pair-turns-a-few-degrees-every.md) |
| JP-12 | Walking columns | - | 2 per Beat | the Site pair translates, across its axis today, along it at the P4 working point | unfiled | this page |
| JP-13 | Rising and sinking columns | - | 2 per Beat | the whole Pattern rides the Platform up and down in z; the planes stay fixed to the Platform centroid | idea | [IDEA-13](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-13-rising-and-sinking-columns-the-whole-pattern-rides-the.md) |
| JP-14 | Centre and orbit | - | 1 + N | Ball 1 in a column at the centre, Ball 2 stepping around a circle of radius about 100 mm | idea | [IDEA-14](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-14-centre-and-orbit-ball-1-in-a-column-ball-2-on-a-circle.md) |
| JP-15 | Over the top | - | 3 | Ball 1 straight up at the centre, Ball 2 arcing over it from side to side; the two-step case of JP-14, needs P4 | idea | [IDEA-15](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-15-over-the-top-ball-1-straight-up-ball-2-arcs-over-it.md) |
| JP-16 | Wide columns | - | 2 | Columns at 175 to 200 mm separation; needs the P4 working point | unfiled | this page |
| JP-18 | Crossing columns | - | 2 | each ball thrown across to the other Site, so the balls cross in the air (a one-Hand shower); not yet probed | unfiled | this page |

**Rung status, 2026-11-03 (second flight, both gates not met; both stay *idea* until a gate is met).**

- JP-9 (IDEA-10): best 18 consecutive Catches at 1.00/0.90 and 15 at 1.05/0.95 over 11 Attempts; Tracker apex difference 119.2 mm and 89.7 mm against 100; launch iq at most 36.5 A. Five of 11 Attempts ended on Ball 2's first Throw landing about 180 mm outward. Ball 1 reached only 1.019 m when commanded 1.05.
- JP-10 (IDEA-11): at 45 deg two of five Attempts COMPLETED 19/19 (a new record, with the Stop Throw); at 90 deg none of seven (best 12/12), Ball 2 landing 37-50 mm outward against a 10 mm outward authority. `plant_id` was still not set per angle.
- With Throws 20 the 20th Throw is the Stop Throw, so a full Attempt reads 19/19; both Rungs now fly Throws 21 for a `COMPLETED (20/20 caught)` reading.

**Rung status since (2026-11-27).**

- JP-10 (IDEA-11): Rung accepted by the owner 2026-11-18. 45 deg flew 20/20 twice; 90 deg flew 20/20 and 19/19 at Apex 0.975 with no tilt-back on plant `turned90`, scatter inside the control bars. The outward first Throw of 2026-11-03 (BUG-63) has not recurred.
- JP-5 (IDEA-9): flown 2026-11-20, 25/25 then 29/29 consecutive Catches.

**Rung status, 2026-11-30 (JP-11 first flight, gate not met; stays *idea*).**

- JP-11 (IDEA-12): first flown 2026-11-30 as `columns_rotating`. 5 deg per Beat: 26/27 and 13/14. 10 deg per Beat (the gate, 36 consecutive Catches): 7/8, then two Attempts ended LANE_REFUSED at about 7 and 18 real Catches (BUG-58 class, a Hand cover lapse after a bridge stall; the counted 9/9 and 21/21 include Throws that never flew, BUG-167). 20 deg per Beat: 10/12, 7/8, 3/5.
- JP-10 (IDEA-11): 2026-11-30, no Attempt completed: 90 deg 0 of 5 (best 6/8), 45 deg 0 of 3 (best 14/15), with Ball Butler's Feed 38 mm short (BUG-160).
- JP-17 (IDEA-16): `human_catch`, the one-Ball step toward it, first flew Armed 2026-11-30: 5 of 15 and 7 of 15 lobs Caught (gate 10); 10 lobs of the first goal landed outside the 0.150 m box and were refused with nothing moved.

**Rung status, 2026-12-06 (JP-11 gate met).**

- JP-11 (IDEA-12): flown as `columns_rotating` at 10 deg per Beat, 37 of 37 consecutive Catches (one full turn) on the seventh Attempt of the second robot Sitting of 2026-12-06. The gate is met and the Item is closed.

## With a human partner

| ID | Name | Machine label | Sites | What moves | Status | Where |
|---|---|---|---|---|---|---|
| JP-17 | Cascade with a partner | `human_catch`, `human_exchange` | robot 1, human 1 | a plain three-ball cascade, the owner's hand being the second Hand, the Platform held tilted toward them | idea | [IDEA-16](https://github.com/Project-DeepBlue-Juggling/Jugglebot/blob/main/map/idea-jp-17-three-ball-cascade-with-the-owner-as-the-second-hand.md) |

The Feed (the goal label `reload`, the Ball Butler placing a ball in the Cup) is not a Pattern and has no JP number; the records ledger says the same.
