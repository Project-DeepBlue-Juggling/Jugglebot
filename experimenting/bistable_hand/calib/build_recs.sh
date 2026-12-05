#!/bin/bash
# landings.py on every extracted bag that has no record file yet
source ~/Desktop/PDJ_venv/venv/bin/activate
cd "$(dirname "$0")"
for f in ../data/landings/*.npz; do
  [ -f "${f%.npz}_rec.pkl" ] && continue
  [ $(stat -c %s "$f") -lt 100000 ] && continue
  nice -n 10 python landings.py "$f" 2>&1 | grep -v "Warn\|_methods\|ret = " | cut -c1-175
done
