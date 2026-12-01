---
title: "Wave camera adapter FW 2: EDGE-only GPI2 (start and stop are each one pulse), bounded missed-toggle recovery on starts"
type: bugfix
date: 2026-12-01
status: complete
phase: "Wave camera"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/src/record_fsm.h
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/src/record_ctrl.cpp
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/src/record_ctrl.h
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/src/main.cpp
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/src/console.cpp
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/src/pin_io.cpp
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/include/config.h
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/test/test_record_fsm/test_record_fsm.cpp
  - ros_ws/src/jugglebot/WaveCamera_ESP_code/README.md
  - ros_ws/docs/wave_camera_can_adapter.md
  - ros_ws/docs/wave_camera_findings.md
subsystem: [firmware, tracking]
---

## Summary

The Wave resets its GPI setting to EDGE at every power-on (owner, 2026-12-01; it
cannot be made to persist), but adapter FW 1 drove GPI2 as if LVL: hold low to
record, release to stop. In EDGE the camera toggles on each rising edge and ignores
the falling one, so at the 2026-12-01 Sitting (bag `2026-12-01_20-38-26`) every REC
reported CLIP_MISSING and every STOP toggled the camera: 4 takes, 2 clips covering
the gaps. Owner decision: CAN mode is EDGE-only.

FW 2 (`FW_VERSION` 2) drives gpi2_drive's edge-mode toggle (20 ms low, >= 500 ms
between rising edges) for both start and stop, and stamps START / STOP at the first
30 Hz tick after the pulse's RISING edge. Starts are verified by the
`Created new clip.` line. With no line, a second pulse assumes a missed toggle (the
camera was already recording) and restarts it. If that pulse is silent too, a third
and last pulse leaves the camera recording, and START reports CLIP_MISSING as before
(`START_MAX_PULSES` = 3, no loop). Recovery pulses go only to a camera that ticked
after the edge. A stop is one pulse and cannot be verified. Intent-timeout auto-stop
is a pulse, or drops a start pulse that has not reached the pad yet. TICK_LOST ends
the take without a pulse.

The operator may also use the camera's own REC button (owner, same day). The STOP
is now held for the 150 ms clip window after its tick. A clip line there means the
take had been stopped by the button and the stop pulse restarted the camera, so one
more pulse (min-high spaced) stops it. The STOP is then emitted with the first
pulse's stamp, an upper bound on the true end, and a console WARN is logged. Known
limitation: a 0.5-1 s stray clip remains. A button start while IDLE is noted
(`button_start_seen`) but not adopted: it carries no host seq, and a second silent
press could already have stopped it. The next CAN start instead relies on the
missed-toggle recovery, which is the simpler of the two options. The 3-bit reason
field is full, so neither case is flagged on the wire. There is no wire or host
change. The design is in `wave_camera_can_adapter.md` § 5.6.

BUG-13 (CLIP_MISSING on the first start after a camera power-cycle, 2026-10-25) fits
the same root cause: the power-cycle reset the camera to EDGE.

## Verification

- 2026-12-01, `pio test -e native` (WaveCamera_ESP_code): **90/90 pass**
  (test_record_fsm 29, rewritten for an EDGE camera model: a rising-edge toggle at
  the next tick, a clip line only on start, and a REC button). Two mutations were
  checked: stamping from the falling edge fails 3 tests, and disabling the stop
  correction fails the button-stop test.
- 2026-12-01, `pio run -e esp32dev` on the Jetson: first failed in the untouched
  `pin_io.cpp` (`GPIO_PIN_MUX_REG` undeclared: the Jetson's floating
  `platform = espressif32` is 9.0.0, Arduino-ESP32 3.x, where `soc/io_mux_reg.h` no
  longer pulls in `soc/gpio_periph.h`). Fixed with an explicit
  `#include <soc/gpio_periph.h>` (declares it under both core generations); then
  **SUCCESS** (RAM 21.3 %, flash 26.3 %), and `pio test -e native` re-run: 90/90 pass.
- 2026-12-01, flashed from the Jetson, at the owner's request:
  `pio run -e esp32dev -t upload --upload-port /dev/ttyUSB0`: SUCCESS, hash verified.
  Console after reset: `boot: fw 2 wire 1`, `REC mode=edge`, CAN up 1 Mbit/s,
  `BOOT -> IDLE`, `tx_ok=55 tx_failed=0`.
- 2026-12-01, owner bench check with the launch up and the camera freshly powered
  (EDGE): (1) GUI REC→STOP ×3, (2) camera-button start then GUI REC, (3) GUI REC,
  camera-button stop, GUI STOP. **All three behaved as expected** (owner).
- Gate: see the commit message.
