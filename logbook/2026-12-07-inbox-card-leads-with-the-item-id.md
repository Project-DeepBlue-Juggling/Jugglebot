---
title: "Map app: an Inbox card's header leads with the Item ID and names the kind once (BUG-189)"
type: bugfix
date: 2026-12-07
status: complete
phase: "night-shift"
subsystem: map-app
files_changed:
  - "jugglebot-map: frontend/src/pages/FrontPage/InboxCard.tsx"
  - "jugglebot-map: frontend/src/pages/FrontPage/FrontPage.test.tsx"
  - "jugglebot-map: frontend/src/pages/FrontPage/README.md"
---

# An Inbox card's header leads with the Item ID (BUG-189)

**What and why.** An Inbox wall card's header named the kind twice. It opened with the kind label chip (`Bug`), then showed status, priority, effort and hardware, then the ID pill, which carries its own kind pill (`Bug BUG-181`). The owner asked for the first label to go and the ID to lead. `CardShell` takes an `idFirst` flag, which `InboxCard` sets. When the Item has a short ID, the header opens with the ID pill (`Bug BUG-181`), followed by status, priority, effort, hardware, any stale badge and the age, and the label chip is not drawn. An Item with no short ID keeps the label chip, so its kind still shows. `TicketCard` is unchanged: its label is the ticket type (research, task), which the ID pill does not carry.

**Verification.**
- New test `frontend/src/pages/FrontPage/FrontPage.test.tsx` › `InboxCard` › "leads the header with the Item ID and does not repeat the kind (BUG-189)". It fails without the `InboxCard.tsx` change (2026-12-07, `night_shift_nonet.sh npx vitest run src/pages/FrontPage/FrontPage.test.tsx -t BUG-189` with the change stashed: 1 failed) and passes with it (the same file in full: 21 of 21 passed).
- The app suite's result is recorded in the Night Shift report of 2026-12-07 (`docs/night-shift/2026-12-07.md`).
- Only eyes can confirm the header looks right on the live wall.
