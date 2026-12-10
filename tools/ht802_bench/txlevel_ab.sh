#!/bin/bash
# usage: [DRN=n] [APPLE_BENCH_DATA_UCODES=list] txlevel_ab.sh <name> [ME_V34_TX_DBM0]
# One bounded live call to v90d through the HT802.
# Defaults (2026-12-10): TX -17 dBm0 (pass -14 for the old level); downstream drn 14 = 45333 on the
# max-min-gap Ucodes, with apple-native-call's echo canceller on (0 wrong decisions per 1000
# codewords on 2 calls; 34667 was the ceiling without it).  DRN=6 gives 34667, DRN=4 32000.  Each
# DRN 4-16 gets its own max-gap list unless APPLE_BENCH_DATA_UCODES is set; set it empty for the
# bench's snapped-even staircase.
cd "${BENCH_DIR:-/root/ht802-bench/engine-head}" || exit 1
n=$1; lvl=$2
if pgrep -x apple-native-ca >/dev/null; then echo BUSY; exit 3; fi
extra=; [ -n "$lvl" ] && extra=ME_V34_TX_DBM0=$lvl
DRN=${DRN:-14}
if [ -z "${APPLE_BENCH_DATA_UCODES+set}" ]; then
  case $DRN in
    4) APPLE_BENCH_DATA_UCODES=32,52,64,71,78,82,86,90 ;;
    5) APPLE_BENCH_DATA_UCODES=30,51,62,69,75,80,83,86,89 ;;
    6) APPLE_BENCH_DATA_UCODES=26,47,57,65,70,75,80,83,86,89,92 ;;
    7) APPLE_BENCH_DATA_UCODES=24,44,54,63,68,73,78,81,84,87,90,93 ;;
    8) APPLE_BENCH_DATA_UCODES=24,44,54,62,67,71,75,79,82,84,86,88,90 ;;
    9) APPLE_BENCH_DATA_UCODES=21,39,50,57,64,68,72,76,80,82,84,86,88,90,92 ;;
    10) APPLE_BENCH_DATA_UCODES=20,38,49,55,61,66,69,72,75,78,81,83,85,87,89,91 ;;
    11) APPLE_BENCH_DATA_UCODES=18,35,45,52,57,62,66,69,72,75,78,80,82,84,86,88,90,92 ;;
    12) APPLE_BENCH_DATA_UCODES=16,32,40,48,52,56,60,64,66,68,70,72,74,76,78,80,81,82,83,84,85 ;;
    13) APPLE_BENCH_DATA_UCODES=16,32,40,48,52,56,60,64,66,68,70,72,74,76,78,80,81,82,83,84,85,86,87 ;;
    14) APPLE_BENCH_DATA_UCODES=16,32,40,48,52,56,60,64,66,68,70,72,74,76,78,80,81,82,83,84,85,86,87,88,89,90 ;;
    15) APPLE_BENCH_DATA_UCODES=12,26,35,41,47,51,54,57,60,63,65,67,69,71,73,75,77,79,80,81,82,83,84,85,86,87,88,89,90 ;;
    16) APPLE_BENCH_DATA_UCODES=10,23,33,38,43,48,51,54,57,60,63,65,67,69,71,73,75,77,79,80,81,82,83,84,85,86,87,88,89,90,91,92 ;;
  esac
fi
export APPLE_BENCH_DATA_UCODES
# Exit 6 = a SIT before answer (misdial); redial, at most SIT_REDIALS (2) times.
# Exit 4 = the Apple's USB IN started silent; exit 5 = the session's TX was
# bursting in CM (duplex guard) and it hung up.  Either way reset the device
# and run again; a re-armed or bursting session's TX is unreliable.  Only the
# first two bursts hang up (BURST_REDIALS, default 2); after that the guard cuts
# TX 10 dB instead.  Each attempt's log is kept, after a [BENCH] attempt line.
: > $n.log
redials=${BURST_REDIALS:-2}
sit_redials=${SIT_REDIALS:-2}
for try in 1 2 3 4 5 6 7 8; do
  hang=0; [ "$redials" -gt 0 ] && hang=1
  sit=0; [ "$sit_redials" -gt 0 ] && sit=1
  echo "[BENCH] attempt $try" >> $n.log
  timeout -k 7s 65s env APPLE_BENCH_BURST_HANGUP=$hang APPLE_BENCH_SIT_HANGUP=$sit APPLE_BENCH_CLOCK=1 APPLE_BENCH_CP6=1 APPLE_BENCH_CP6_WIDE=1 APPLE_BENCH_DATA_DRN=$DRN APPLE_BENCH_DATA_LEVEL=5500 APPLE_BENCH_DTMF_SLOW=1 ME_V42_T400_MS=3000 ME_V90_ANALOGUE_JA_SD_BAR_MS=3000 ME_DATA_COMPRESSION=none V42_FRAME_LOG=2 $extra V90A_RX_CODEWORD_DUMP=$n.cw DS_RX_BIT_DUMP=$n.bits APPLE_BENCH_TX_TAP=$n.tx.s16 ./apple-native-call v90 $n.rx.s16 >> $n.log 2>&1
  rc=$?
  [ $rc -ne 4 ] && [ $rc -ne 5 ] && [ $rc -ne 6 ] && break
  if [ $rc -eq 6 ]; then
    sit_redials=$((sit_redials-1))
    echo "[BENCH] attempt $try: SIT before answer (misdial); redialling" >> $n.log
  elif [ $rc -eq 5 ]; then
    redials=$((redials-1))
    where=$(grep -a "hanging up (exit 5" $n.log | tail -1 | sed -E 's/.*\[DUPLEX\] ([A-Za-z]+).*/\1/')
    echo "[BENCH] attempt $try: TX bursts in ${where:-CM}; hung up; resetting the device and redialling" >> $n.log
  else
    echo "[BENCH] attempt $try: USB IN silent at start; resetting the device" >> $n.log
  fi
  python3 "$(dirname "$0")/usbreset.py" >> $n.log 2>&1 || python3 ./usbreset.py >> $n.log 2>&1
  # A hung-up call needs time to clear at the far end before the redial.
  [ $rc -ne 4 ] && sleep 12 || sleep 3
done
(exit $rc)
echo exit=$?
grep -a -o "startup complete after B1d.*" $n.log | tail -1
grep -a -o "B1d [0-9]*/48 frames with [0-9]* bit errors" $n.log | tail -1
grep -a -c "LAPM connected" $n.log; grep -a -E "PPP verified|invalid N" $n.log | tail -2
