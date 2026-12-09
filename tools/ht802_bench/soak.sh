#!/bin/bash
# soak.sh <tag> <calls> [gap_s]   bench-default calls, one line per call
cd "${BENCH_DIR:-/root/ht802-bench/engine-head}" || exit 1
tag=$1; calls=$2; gap=${3:-90}
for i in $(seq 1 "$calls"); do
  n=soak-$tag-$i
  ./txlevel_ab.sh "$n" > /dev/null
  if grep -a -q -E "No USB input|USB input silent at start; no call" "$n.log" && ! grep -a -q "Off hook" "$n.log"; then o=USBDEAD
  elif ! grep -a -q "ANS detected" "$n.log"; then o=BUSY
  elif grep -a -q "exact_echo_cookie=1" "$n.log"; then o=PPP
  elif grep -a -q "enter DATA" "$n.log"; then o=DATA
  else o=NODATA; fi
  rs=$(grep -a -c "resending INFO0a" "$n.log")
  ra=$(grep -a -c "re-arming" "$n.log")
  rs2=$(grep -a -c "USB IN silent at start; resetting" "$n.log")
  st=$(grep -a -o "startup complete after B1d.*" "$n.log" | tail -1 | sed 's/startup complete after B1d //')
  b1=$(grep -a -o "B1d [0-9]*/48 frames with [0-9]* bit errors" "$n.log" | tail -1 | grep -o "with [0-9]*" )
  echo "$n $o resend=$rs rearm=$ra reset=$rs2 $st B1d-$b1"
  [ "$i" -lt "$calls" ] && sleep "$gap"
done
echo SOAK_DONE
