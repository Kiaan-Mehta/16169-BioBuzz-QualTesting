#!/bin/sh
# HIVE tip check (AutoBlocks.CHECK_TIPS and CAMERA_SETS_RAISED, off by default, turned on here with -Dcamraised=true -Dchecktips=true): every routine (red and blue, shooting on the move on/off) with the turret
# camera reporting expected TIPs that didn't happen (misses), one verify run per case, each judged by check_verify.py.
#   tipfail=1      the preload's TIP doesn't happen
#   tipfail=2      the second expected TIP doesn't
#   tipfail=1,2    the first two don't (the first retry misses too)
#   tipfail=all    none ever does: it keeps refilling and shooting that CELL while AUTO time allows, then parks
#   late           the first doesn't, and the camera only says so 5 s after the volley (it saw the HIVE late)
#   blind          the camera never sees the HIVE: no answers, the count's TIPs stand (like before the tip check)
# Results go to $OUT (default /tmp/tipcheck), one file per case. Prints one summary line per case and any failures.
cd "$(dirname "$0")"
OUT=${OUT:-/tmp/tipcheck}; mkdir -p "$OUT"
for c in "1:-Dtipfail=1" "2:-Dtipfail=2" "12:-Dtipfail=1,2" "all:-Dtipfail=all" "late:-Dtipfail=1 -Dtiplate=5" "blind:-Dhivecam=blind"; do
  name=${c%%:*}; opts=${c#*:}
  SIM_OPTS="-Dcamraised=true -Dchecktips=true $opts" ./verify.sh > "$OUT/$name.txt" 2>&1
  echo "$name ($opts): $(python3 check_verify.py "$OUT/$name.txt" | head -1)"
  python3 check_verify.py "$OUT/$name.txt" | tail -n +2
  echo "   refill trips: $(grep -o 'refills=[0-9]*' "$OUT/$name.txt" | sort | uniq -c | tr '\n' ' ')"
done
