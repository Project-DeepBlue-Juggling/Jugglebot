---
id: BUG-215
kind: bug
title: 'fw54_bench_stall: hand_step_rev is not a step measure, so the catch-up verdict line fails on clean strokes'
status: inbox
created: '2026-12-12'
updated: '2026-12-12T03:36:21Z'
owners: []
priority: low
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: tests-tooling
blocked_by: []
links:
- feature-bench-hand-a-late-setpoint-frame-followed-at-once-by-its
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-15'
night_skip_note: The catch-up verdict line it fixes exists only on branch offline/emit-catch-up. The night fixes it once that branch is on main.
---

Sitting 2026-12-12 (FEAT-80, sheet 2026-12-12-bench-hand-2). The probe on branch offline/emit-catch-up ended exit 1 on its line "no catch-up cell worse than its skip cell", naming six cells by hand_step_rev.

That column is the largest difference between consecutive /hand_telemetry position samples near the pair. It reads 0.72 rev on a clean stroke with no late frame. At 40 rev/s the measured position advances about 0.36 rev per update, and 10.5 percent of cruise samples carry two updates. The measured velocity stays smooth at 38 to 41 rev/s.

It also marks catch-up as worse wherever catch-up finished the stroke and skip stopped short.

## Fix

- Judge the pair by something that does not depend on sample pairing: peak measured velocity over the nominal 40 rev/s, or position error against the commanded stroke.
- Compare only cells where neither stroke stopped.
- Add repeat clean strokes, so there is a scatter to compare against.

Unexplained from the same bag: plateau Hand current is 3.3 to 5.8 A on the unstopped catch-up cells against 3.1 to 3.8 A on the three clean skip strokes (gap 0 mean 5.0 A, gap 3 mean 3.9 A). There is one reference stroke per phase, so this is not decidable.

Data: rosbag 2026-12-12_14-16-18 and temp/probes/fw54_bench_stall_bench_20261212_142150.csv.
