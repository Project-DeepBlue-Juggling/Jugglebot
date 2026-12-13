---
title: "A bare pytest run now gets the gate's one-thread BLAS/OpenMP limit from tests/conftest.py, not a pool per core inside every worker"
type: bugfix
date: 2026-12-13
status: complete
phase: "Tooling"
files_changed:
  - tests/conftest.py
  - logbook/2026-12-13-pytest-one-thread-per-worker.md
  - logbook/INDEX.md
---

**What / why.** Only `run_tests.sh` exported the one-thread limit, so a direct
`pytest -n 3` started a thread pool per core in every worker. On 2026-12-13 such
a run (`tests/ros/test_skill_node_nominate.py`) held load near 18 on 6 cores and
hit its 25-minute timeout; the same file's tests summed to 239 s in that night's
nightly. `tests/conftest.py` now sets the four variables with `setdefault`
before numpy loads.

**Verification.** 2026-12-13, a throwaway test doing a 600x600 solve, run as
`env -u OMP_NUM_THREADS -u OPENBLAS_NUM_THREADS python -m pytest -n 2`:
**12 threads in the worker before, 2 after**. The slow file has not been re-timed
on an idle box, so the cause of its timeout is inferred, not shown.
