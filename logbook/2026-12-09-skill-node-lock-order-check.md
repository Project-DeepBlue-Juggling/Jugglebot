---
title: "A static lock-order check over SkillNode: no lock re-entered while held, no lock-order cycle, no method defined twice (the class behind BUG-201)"
type: bugfix
date: 2026-12-09
status: complete
phase: "Sitting 2026-12-09 follow-up, held branch offline/fixes-2026-12-07-hop"
related_issues: [BUG-201]
files_changed:
  - tests/ros/test_skill_node_lock_order.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - logbook/2026-12-09-skill-node-lock-order-check.md
  - logbook/INDEX.md
---

# A static lock-order check over SkillNode

**Why.** BUG-201 (`logbook/2026-12-09-human-catch-reload-lock-deadlock.md`) was one path on which a SkillNode method
held `_reload_lock` and reached a `with self._reload_lock:`. It deadlocked the whole node twice at the Sitting of
2026-12-09. The offline gate never saw it, because the path ran only while mocap reported the Robot frame unsettled,
and no test produces that. Fixing that one path leaves the class open: any other path the source spells out, under any
runtime condition, would hang the node the same way, with the action cancel dead.

**What changed.**
- **New `tests/ros/test_skill_node_lock_order.py`.** It reads the AST of `SkillNode`: no ROS, and no node is built.
  - **The model.** `with self._x_lock:` holds a lock for its body. `self._x_lock.acquire(...)` holds it until a
    statement that calls `.release()`. A `self.m()` call made while holding a lock inherits every lock `m` may take,
    transitively. A non-blocking acquire is never a wait.
  - **The asserts:**
    - no `threading.Lock` is taken, blocking, while the same thread may hold it;
    - the held-while-acquiring graph has no cycle;
    - no method is defined twice.
  - **Checker tests.** Nine tests run the checker itself on known shapes:
    - the BUG-201 shape is found, and its fix passes;
    - acquire-until-release is followed;
    - a non-blocking acquire is not a deadlock;
    - an RLock may be re-entered;
    - a two-lock cycle is found;
    - a duplicate method is found;
    - a vacuity guard checks that the model still sees the live node's locks.
  - **Limits, stated in the docstring:** callables handed to other objects are not followed (executor callbacks,
    timers, subscriptions), and neither are locks in other modules or dynamic dispatch.
- **`skill_node.py`: the first of two identical `_attempt_running` definitions is deleted.** The second, later in the
  class, was the one that ran. `main` has the same duplicate, and this deletion reaches `main` with the branch.

**What it finds on the code.**
- **On 93c53c5d (before BUG-201's fix):** exactly one self-deadlock, `_hc_service:7714 -> _attempt_running:6166`, and
  no cycle.
- **On this tip:** none. The graph has four edges:
  - `_tick_lock -> _reload_lock` (16 sites);
  - `_tick_lock -> _pending_lock`;
  - `_goal_start_lock -> _reload_lock`;
  - `_goal_start_lock -> _motion_note_lock`.
- Nothing takes those locks in the opposite order.

**Verification.**
- 2026-12-09, `python -m pytest tests/ros/test_skill_node_lock_order.py -q -p no:xdist`: **11 passed**.
- Before the duplicate was deleted, the duplicate test failed with `['_attempt_running']`.
- The checker run against the 93c53c5d source reports the BUG-201 self-edge.
- 2026-12-09, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on the branch with `main` merged (0988407e):
  **parallel 13100 passed, 60 skipped, 1 xfailed in 1002.97 s; serial 18 passed; RESULT PASS** (total 1092 s).
