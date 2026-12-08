#!/bin/sh
# Regenerates everything after a change to FieldPoses, Pickup, Router or the auto blocks:
#   1. travel legs in Leg.java (Router, every pair of pickup ends)
#   2. every order of the pickups in the simulator, both shooting modes (search.json)
#   3. the fastest good order per set, its time checks and name (picked.json) -> Routine.java
#   4. recordings of every routine for the menu page (menu/data.json)
set -e
cd "$(dirname "$0")"
./build.sh
(cd .build && java -cp out LegGen fine 2>/dev/null) | python3 setlegs.py
./build.sh
python3 search.py 4
python3 pick.py
python3 emit_routines.py
./build.sh
python3 record.py
python3 build_data.py
echo "done: Leg.java, Routine.java and menu/data.json updated. Check with ./verify.sh"
