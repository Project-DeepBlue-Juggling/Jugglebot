---
id: BUG-190
kind: bug
title: The offline Learner replay probe pools all release kinds
status: inbox
created: '2026-12-07'
updated: '2026-12-06T15:52:35Z'
owners: []
priority: low
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: learner
blocked_by: []
links: []
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-07'
night_skip_note: The Hop's release kind and 70 mm cap exist only on offline/fixes-2026-12-06-int; builds after it merges (the probe also reads v1 Memory only).
---

The offline Learner replay probe `tools/probes/learner_replay_production.py` pools all release kinds in its headline numbers and uses the 30 mm lateral cap, not the Hop's 70 mm authority (held branch offline/fixes-2026-12-06-int).

## Wanted
- Split the headline numbers by release kind (the Hop apart from the rest) before the probe is used on a Memory recorded after 2026-12-06.
- Read the lateral cap from the same setting the node uses, so the Hop is replayed at 70 mm.
