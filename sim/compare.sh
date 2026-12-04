#!/usr/bin/env bash
# turret.py as it is vs. the same with extra options, every scenario, one table.
#   sim/compare.sh                       40 s per run, current turret vs. the experimental fixes
#   sim/compare.sh 60 walk orbit         seconds, then scenarios
#   NEW="--follow" sim/compare.sh        turret only vs. turret + following
# OLD / NEW are turret.py (or sim/turret_sim.py) options.
set -u
cd "$(dirname "$0")"
DUR=${1:-40}; shift || true
SCENS=${*:-static walk two cross orbit lead}
OLD=${OLD:-""}
NEW=${NEW:-"--controller pi --range-limit"}
mkdir -p logs/compare
row() {  # scenario label args
  # shellcheck disable=SC2086
  .venv/bin/python run.py "$1" --time "$DUR" --no-window $3 > /dev/null 2>&1
  cp "logs/$1-sim.log" "logs/compare/$1-$2.log"
  local trk bur res
  trk=$(sed -n 's/^Tracking: nearest visible person within 5 deg \([0-9]*%\).*mean error \([0-9.]*\) deg.*/\1  \2/p' "logs/$1-sim.log")
  bur=$(sed -n 's/^Bursts: \([0-9]*\) fired, \([0-9]*\) hit./\1  \2/p' "logs/$1-sim.log")
  res=$(sed -n 's/^RESULT: //p' "logs/$1-sim.log")
  printf "%-8s %-5s %6s %9s %7s %5s   %s\n" "$1" "$2" $trk $bur "${res:-ERROR}"
}
printf "%-8s %-5s %6s %9s %7s %5s   %s\n" scenario run "in 5°" "mean err" bursts hits result
for s in $SCENS; do row "$s" old "$OLD"; row "$s" new "$NEW"; done
echo "old: turret.py${OLD:+ $OLD}    new: $NEW    logs: sim/logs/compare/"
