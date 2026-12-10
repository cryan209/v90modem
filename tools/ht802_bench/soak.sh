#!/bin/bash
# soak.sh <tag> <calls> [gap_s]   bench-default calls, one line per call
cd "${BENCH_DIR:-/root/ht802-bench/engine-head}" || exit 1
tag=$1; calls=$2; gap=${3:-90}
for i in $(seq 1 "$calls"); do
  n=soak-$tag-$i
  ./txlevel_ab.sh "$n" > /dev/null
  # Score the last attempt only (a burst redial leaves the first call's lines).
  last=$(awk '/^\[BENCH\] attempt [0-9]+$/{buf=""} {buf=buf $0 "\n"} END{printf "%s", buf}' "$n.log")
  if ! grep -a -q "Off hook" <<<"$last" && grep -a -q -E "No USB input|USB input silent at start; no call" <<<"$last"; then o=USBDEAD
  elif ! grep -a -q "ANS detected" <<<"$last"; then o=BUSY
  elif grep -a -q "exact_echo_cookie=1" <<<"$last"; then o=PPP
  elif grep -a -q "enter DATA" <<<"$last"; then o=DATA
  else o=NODATA; fi
  rs=$(grep -a -c "resending INFO0a" "$n.log")
  ra=$(grep -a -c "re-arming" "$n.log")
  rs2=$(grep -a -c "USB IN silent at start; resetting" "$n.log")
  rd=$(grep -a -c "TX bursts in [A-Za-z]*; hung up" "$n.log")
  sr=$(grep -a -c "SIT before answer (misdial); redialling" "$n.log")
  st=$(grep -a -o "startup complete after B1d.*" <<<"$last" | tail -1 | sed 's/startup complete after B1d //')
  b1=$(grep -a -o "B1d [0-9]*/48 frames with [0-9]* bit errors" <<<"$last" | tail -1 | grep -o "with [0-9]*" )
  echo "$n $o resend=$rs rearm=$ra reset=$rs2 redial=$rd sit=$sr $st B1d-$b1"
  [ "$i" -lt "$calls" ] && sleep "$gap"
done
echo SOAK_DONE
