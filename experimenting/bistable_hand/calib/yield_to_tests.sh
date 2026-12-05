#!/bin/bash
# Pause this study's heavy jobs while a test suite runs on the box (the 02:00 nightly, the Night Shift
# gate, another session's gate): concurrent load fails the repo's wall-clock `serial` tests.
# Matches on the START of each process's command line, so shells that merely mention these names
# are not touched.  Ends when calib/.yield_stop exists.
here="$(cd "$(dirname "$0")" && pwd)"
mine() { ps -eo pid=,args= | awk '$2 ~ /python/ && $3 ~ /^(extract_landings|replay|calibrate|tolerance|throw_real)\.py$/ {print $1}'; }
tests() { ps -eo args= | awk '($1 ~ /python/ && ($2 ~ /pytest$/ || ($2 == "-m" && $3 == "pytest"))) || $1 ~ /pytest$/ || $2 ~ /(run_tests|nightly_suite)\.sh$/ {f=1} END {exit !f}'; }
state=run
while [ ! -f "$here/.yield_stop" ]; do
  hm=$(date +%H%M)
  if tests || [ "$hm" = 0159 ] || [ "$hm" = 0200 ]; then want=stop; else want=run; fi
  p=$(mine)
  if [ -n "$p" ]; then
    if [ $want = stop ]; then kill -STOP $p 2>/dev/null; else kill -CONT $p 2>/dev/null; fi
  fi
  if [ $want != $state ]; then echo "$(date +%T) $want"; state=$want; fi
  sleep 4
done
p=$(mine); [ -n "$p" ] && kill -CONT $p 2>/dev/null
echo "$(date +%T) guard ended"
