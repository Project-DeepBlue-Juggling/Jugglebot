---
id: TKT-124
kind: ticket
title: 'BUG-195: should one BUS_OFF sample keep forcing a Fault and Stow, and should the host latch it until the bus is quiet?'
status: complete
created: '2026-12-08'
updated: '2026-12-08T22:05:37Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: bug-a-single-100-ms-bus-off-sample-forces-a-fault-and-a-stow-and
type: question
---

One 100 ms /robot_state sample of core bus BUS_OFF forces ACTIVE to FAULT and a Stow, and the Fault clears itself, so on 2026-12-07 the operator re-armed three times onto the same storming bus (BUG-195; the bus fault itself is BUG-193). The host has no sustain and no latch for BUS_OFF; the firmware's error-passive gate has a 1.0 s sustain.

## Options

- A. Keep the single-sample Fault and latch it on the host: clear_errors is refused until the core bus has read OK with no transmit-error growth for a quiet window you name (for example 10 s). Recommended.
- B. Keep the single-sample Fault, latched only until the operator's clear_errors.
- C. Fault only on a sustained BUS_OFF (for example 2 consecutive samples, 200 ms), no latch.
- D. Leave it as it is; the approved console lines name the fault.

## What each answer unblocks

A or B lets a night build the host latch with a state machine test (A needs the quiet window in seconds). C lets a night build the sample counter. D closes the Item.

## Recommendation

A. A sustain lets the Platform keep moving on a bus that is dropping frames, and without a latch the operator re-arms into the storm. Answer with the letter, and for A the quiet window.

## Answer

Yep. Go Option A with a 5 second window
