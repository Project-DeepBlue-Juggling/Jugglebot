---
id: TKT-122
kind: ticket
title: 'IDEA-33 held on night-shift/2026-12-03-IDEA-33: apply the audit''s 2 fixes and merge, apply only the first, merge as is, or drop?'
status: complete
created: '2026-12-03'
updated: '2026-12-02T21:25:07Z'
owners: []
priority: low
effort: xs
hardware: none
owner: decision
radius: local
area: tests-tooling
blocked_by: []
links: []
parent: idea-a-sitting-sheet-gives-the-tee-log-name-for-a-relaunch-within
type: question
---

IDEA-33 is built on night-shift/2026-12-03-IDEA-33: `mapkit sheet check` refuses a launch step whose tee does not append, so a relaunch within the step keeps the first launch's log. The audit found two behaviour-affecting findings, so the branch is held and was not gated.

## Open findings

1. The rule looks at the whole step's text, so a step that launches in one action and tees a different command in another action is refused for the wrong tee. The fix: require the launch command in the same action as the tee.
2. A tee with flags and no path at the end of a line reads the flag as the path, so the author sees a misleading message for a line that is invalid anyway. The fix: require the path not to start with a dash.

## Options

1. Apply both fixes: the next night makes them with tests, re-audits, gates and merges on MERGE.
2. Apply only fix 1 and merge.
3. Merge as is.
4. Drop the branch.

## What each answer unblocks

1, 2 or 3: a merge the next night if the gate says MERGE. 4: the Item reopens without a branch. In every case the sentence in `.claude/commands/sitting-sheet.md` telling the author to write `tee -ia` is a day Session's edit.

Recommendation: 1. Both fixes are a few lines in one function, and fix 1 stops the check refusing a correct sheet.

## Answer

Agreed. Go with Option 1
