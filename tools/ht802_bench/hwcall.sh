#!/bin/bash
# hwcall.sh <name> <down|up> <seconds> [ENV=...]: one V.90 call through the Apple's digital loopback (hwloop.h).
cd "${BENCH_DIR:-/root/ht802-bench/timing}" || exit 1
n=$1 leg=$2 sec=$3; shift 3; DRN=${DRN:-14}
uc=$(grep -h -E "^ *$DRN\) APPLE_BENCH_DATA_UCODES=" txlevel_ab.sh | sed 's/.*UCODES=\([0-9,]*\).*/\1/')
for try in 1 2 3 4; do
 rm -f $n.pty; python3 lcp_responder.py $n.pty $((sec+75)) 2>$n.resp & R=$!
 env APPLE_BENCH_NUMBER=1 APPLE_BENCH_HWLOOP=$leg HWLOOP_PTY=$n.pty HWLOOP_LOG=$n.far.log APPLE_BULK_SECONDS=$sec \
  APPLE_BENCH_CLOCK=1 APPLE_BENCH_CP6=1 APPLE_BENCH_CP6_WIDE=1 APPLE_BENCH_DATA_DRN=$DRN APPLE_BENCH_DATA_UCODES=$uc APPLE_BENCH_DATA_LEVEL=5500 \
  APPLE_BENCH_DTMF_SLOW=1 ME_V42_T400_MS=3000 ME_V90_ANALOGUE_JA_SD_BAR_MS=3000 ME_DATA_COMPRESSION=none "$@" \
  timeout -k 7 $((sec+90)) ${HW_BIN:-./bulk-ppp/apple-bulk-ppp} v90 $n.rx.s16 >$n.log 2>&1; rc=$?
 kill $R 2>/dev/null; wait $R 2>/dev/null
 [ $rc = 4 ] || break; python3 usbreset.py >/dev/null; sleep 2
done
echo "$n rc=$rc try=$try $(grep -a -o 'startup complete after B1d.*' $n.log | tail -1) | $(grep -a -o 'BULK. result.*' $n.log | sed 's/\\n//' | cut -c8-210) | $(grep -a -c 'BENCH_X\|retrain attempt' $n.log) retrains | $(grep -a -o 'LOSS.*' $n.log | tail -1) | $(grep -a 'HWLOOP. [0-9]' $n.log) | $(grep -a -h 'LOOP. [0-9]* s of' $n.log | tail -1 | cut -c1-140)"
