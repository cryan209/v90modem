#!/bin/bash
# usage: [DRN=n] [APPLE_BENCH_DATA_UCODES=list] txlevel_ab.sh <name> [ME_V34_TX_DBM0]
# One bounded live call to v90d through the HT802.
# Defaults (2026-12-09): TX -17 dBm0 (pass -14 for the old level); downstream drn 6 = 34667 on the
# max-min-gap Ucodes (0-0.14 wrong decisions per 1000 codewords).  DRN=4 gives 32000.  Each DRN 4-7
# gets its own max-gap list unless APPLE_BENCH_DATA_UCODES is set; set it empty for the bench's
# snapped-even staircase.
cd "${BENCH_DIR:-/root/ht802-bench/engine-head}" || exit 1
n=$1; lvl=$2
if pgrep -x apple-native-ca >/dev/null; then echo BUSY; exit 3; fi
extra=; [ -n "$lvl" ] && extra=ME_V34_TX_DBM0=$lvl
DRN=${DRN:-6}
if [ -z "${APPLE_BENCH_DATA_UCODES+set}" ]; then
  case $DRN in
    4) APPLE_BENCH_DATA_UCODES=32,52,64,71,78,82,86,90 ;;
    5) APPLE_BENCH_DATA_UCODES=30,51,62,69,75,80,83,86,89 ;;
    6) APPLE_BENCH_DATA_UCODES=26,47,57,65,70,75,80,83,86,89,92 ;;
    7) APPLE_BENCH_DATA_UCODES=24,44,54,63,68,73,78,81,84,87,90,93 ;;
  esac
fi
export APPLE_BENCH_DATA_UCODES
# Exit 4 = the Apple's USB IN started silent; reset the device and run again
# (a re-armed session's TX is unreliable).  Each attempt's log is kept.
: > $n.log
for try in 1 2 3 4; do
  timeout -k 7s 65s env APPLE_BENCH_CLOCK=1 APPLE_BENCH_CP6=1 APPLE_BENCH_CP6_WIDE=1 APPLE_BENCH_DATA_DRN=$DRN APPLE_BENCH_DATA_LEVEL=5500 APPLE_BENCH_DTMF_SLOW=1 ME_V42_T400_MS=3000 ME_V90_ANALOGUE_JA_SD_BAR_MS=3000 ME_DATA_COMPRESSION=none V42_FRAME_LOG=2 $extra V90A_RX_CODEWORD_DUMP=$n.cw DS_RX_BIT_DUMP=$n.bits APPLE_BENCH_TX_TAP=$n.tx.s16 ./apple-native-call v90 $n.rx.s16 >> $n.log 2>&1
  rc=$?
  [ $rc -ne 4 ] && break
  echo "[BENCH] attempt $try: USB IN silent at start; resetting the device" >> $n.log
  python3 "$(dirname "$0")/usbreset.py" >> $n.log 2>&1 || python3 ./usbreset.py >> $n.log 2>&1
  sleep 3
done
(exit $rc)
echo exit=$?
grep -a -o "startup complete after B1d.*" $n.log | tail -1
grep -a -o "B1d [0-9]*/48 frames with [0-9]* bit errors" $n.log | tail -1
grep -a -c "LAPM connected" $n.log; grep -a -E "PPP verified|invalid N" $n.log | tail -2
