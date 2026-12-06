---
id: BUG-189
kind: bug
title: Front Page Inbox Wall Item Headings could be improved
status: complete
created: '2026-12-06'
updated: '2026-12-06T15:55:03Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: map-app
blocked_by: []
links:
- logbook/2026-12-07-inbox-card-leads-with-the-item-id.md
filed_by: harrison
parent: map-improvements
---

Currently, the first text on each Item is its type (Bug/Feature/Idea), but this is also repeated just before the Item ID. I propose removing the first descriptor here and move the Item ID to be the first field of the card Heading. Eg. an Item might be "BUG BUG-181 In progress, MEDIUM, S, none 1d"
