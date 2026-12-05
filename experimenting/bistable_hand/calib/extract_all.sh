#!/bin/bash
# sequential, niced; stops if a robot session comes up
source ~/Desktop/PDJ_venv/venv/bin/activate
source ~/Desktop/Jugglebot/tools/lib/live_session.sh
cd "$(dirname "$0")"
for b in "$@"; do
  n=$(basename "$b"); o=../data/landings/$n.npz
  [ -f "$o" ] && continue
  if live_session; then echo "LIVE SESSION - stopping before $n"; exit 3; fi
  nice -n 15 python extract_landings.py "$b" "$o" 2>&1 | grep -v Warn
done
echo ALL_DONE
