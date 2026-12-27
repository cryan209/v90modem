#!/bin/bash
# dmodem_matrix.sh <outdir> [row regex]: D-Modem's interop peers (the callers)
# against half_v90modem (the answerer; the caller for the "we" rows), three calls at a time, through
# D-Modem's interop_call and netsim (docs/dmodem_interop.md).  Each row's line
# and AT commands are those of D-Modem's own row for that peer
# (dsp/test/interop_test.cpp), with our AT commands as the answerer.
#   DMODEM_TEST=<D-Modem build>/dsp/test   (default /root/D-Modem/build/dsp/test)
#   HALF_V90MODEM=<path>                   (default: this checkout's)
#   RT=1                                   pace the calls in real time
#   CAPTURE=1                              save the engine's G.711 RX and TX taps for each call
#   CHECK=1                                require exact data and the designated data modes
#   LIVE=1                                 also the live SIP rows (below), one at a time
#   SIP_V90MODEM=<sip_v90_modem>           for the live "we call" rows (else skipped)
# Prints one line per row: interop_call's status, the caller's CONNECT, the
# data check, and whether our PCM-upstream receiver sent a precoded CPd and
# locked B1u.
OUT=${1:?usage: $0 <outdir> [row regex]}; FILT=${2:-.}
mkdir -p -- "$OUT" && OUT=$(cd -- "$OUT" && pwd) || exit 1
T=${DMODEM_TEST:-/root/D-Modem/build/dsp/test}
US=${HALF_V90MODEM:-$(cd "$(dirname "$0")/.." && pwd)/half_v90modem}
V92Q="ATX3;AT+MS=V92;AT+PIG=0;AT+PQC=0"
LOOP="NET_LOOP=0.45"
# The "we" V.34 rows are our plain V.34 call modem (Intel and SmartLink as
# D-Modem runs them, at 9600 Hz with no loop); V34_TEST_DROP_INFO0A=1 in
# the environment drives it through 11.2.2.1.1 against each answerer.
# The emulated Courier's V.34/V.90 does not work even against D-Modem's own
# modem, so its rows are V.32bis and V.22bis, picked by S registers.
CV32="ATS34=128S56=224S58=33"; CV22="ATS27=4S56=224S58=33&N3"
rows=(
"sl_v92_ulaw|smartlink|ATX3;AT+MS=92|$V92Q|NET=9600:8000:ulaw SMARTLINK_V92FULL=1"
"sl_v92_alaw|smartlink|ATX3;AT+MS=92|$V92Q|NET=9600:8000:alaw SMARTLINK_V92FULL=1"
"sl_v90_ulaw|smartlink|ATX3;AT+MS=90|ATX3|NET=9600:8000:ulaw NET_FLOOR=3"
"hsf_v92_ulaw|hsf|ATX3;AT+MS=V92|$V92Q|$LOOP NET=8000:8000:ulaw"
"hsf_v92_alaw|hsf|ATX3;AT+MS=V92|$V92Q|$LOOP NET=8000:8000:alaw"
"hsf_v90_ulaw|hsf|ATX3;AT+MS=V90|ATX3|$LOOP NET=8000:8000:ulaw"
# V.90 Table 7 bits 33–37. The HSF's -12 dBm0 control reaches PCM data.
"hsf_v90_ulaw_minus12|hsf|ATX3;AT+MS=V90|ATX3|$LOOP NET=8000:8000:ulaw ME_V90_MAX_TX_DBM0_CODE=23"
"ess_v92_ulaw|ess|ATX3;AT+PIG=0|$V92Q|$LOOP NET=8000:8000:ulaw"
"ess_v92_alaw|ess|ATX3;AT+PIG=0|$V92Q|$LOOP NET=8000:8000:alaw"
"ess_v90_ulaw|ess|ATX3;AT+MS=V90|ATX3|$LOOP NET=8000:8000:ulaw"
"agere_v92_ulaw|agere|ATX3;AT+MS=V92;AT+PQC=0|$V92Q|$LOOP NET=8000:8000:ulaw"
"agere_v90_ulaw|agere|ATX3;AT+MS=V90|ATX3|$LOOP NET=8000:8000:ulaw"
"sm56_v90_ulaw|sm56|ATX3;AT+MS=V90|ATX3|$LOOP NET=8000:8000:ulaw"
"pctel_v90_ulaw|pctel|ATX3;AT+MS=V90,1,300,56000|ATX3|$LOOP NET=8000:8000:ulaw"
"broadcom_v92_ulaw|broadcom|ATX3;AT+PIG=0;AT+MS=V92|$V92Q|$LOOP NET=8000:8000:ulaw"
"broadcom_v90_ulaw|broadcom|ATX3;AT+MS=V90|ATX3|$LOOP NET=8000:8000:ulaw"
"intel_v92_ulaw|intel|ATX3;AT+PIG=0|$V92Q|INTEL_RATE=9600 $LOOP NET=9600:8000:ulaw"
"intel_v92_delay_ulaw|intel|ATX3;AT+PIG=0|$V92Q|INTEL_RATE=9600 NET_DELAY=20 NET=9600:8000:ulaw"
"intel_v90_ulaw|intel|ATX3;AT+MS=V90|ATX3|INTEL_RATE=9600 $LOOP NET=9600:8000:ulaw"
"courier_v32b_ulaw|courier|$CV32|ATX3;AT+MS=V32B|$LOOP NET=8000:8000:ulaw"
"courier_v22b_ulaw|courier|$CV22|ATX3;AT+MS=V22B|$LOOP NET=8000:8000:ulaw"
# The peer calls us in plain V.34 (its CM offers no PCM: V.8 7.4 JM).
"hsf_v34_ulaw|hsf|ATX3;AT+MS=V34|ATX3|$LOOP NET=8000:8000:ulaw"
"agere_v34_ulaw|agere|ATX3;AT+MS=V34|ATX3|$LOOP NET=8000:8000:ulaw"
"broadcom_v34_ulaw|broadcom|ATX3;AT+MS=V34|ATX3|$LOOP NET=8000:8000:ulaw"
"ess_v34_ulaw|ess|ATX3;AT+MS=V34|ATX3|$LOOP NET=8000:8000:ulaw"
# V.34 §§9.7 and 10.1.3. Check the ESS's nonlinear downstream at 31200.
# Use the repeatable 3 ms test delay and allow the clean upstream's B1 SNR
# spread without a §11.6 rate change. NET_DELAY can override the test delay.
"ess_v34_3200_31200_ulaw|ess|ATX3;AT+MS=V34|ATX3|NET=8000:8000:ulaw NET_DELAY=${NET_DELAY:-3} ME_V34_BAUD=3200 ME_V34_B1_RATE_MARGIN_DB=3"
# V.44 7.4, 7.11.4: exercise ESS history reinitialization beyond 3072 bytes.
"ess_v34_v44_ulaw|ess|ATX3;AT+MS=V34|ATX3;AT+DS44=3;AT+DR=1|NET=8000:8000:ulaw NET_DELAY=3 ME_V34_BAUD=3200 ME_V34_B1_RATE_MARGIN_DB=3"
# V.34 §11.4.1.2.3. The ESS's receive cap exercises asymmetric MP rates.
"ess_v34_3200_28800_ulaw|ess|ATX3;AT+MS=V34,1,300,28800|ATX3|NET=8000:8000:ulaw ME_V34_BAUD=3200"
"intel_v34_ulaw|intel|ATX3;AT+MS=V34|ATX3|INTEL_RATE=9600 $LOOP NET=9600:8000:ulaw"
"sl_v34_ulaw|smartlink|ATX3;AT+MS=V34|ATX3|NET=9600:8000:ulaw"
"we_hsf_v34_ulaw|hsf|ATX3;AT+MS=V34|ATX3;AT+MS=V34|$LOOP NET=8000:8000:ulaw|we"
"we_agere_v34_ulaw|agere|ATX3;AT+MS=V34|ATX3;AT+MS=V34|$LOOP NET=8000:8000:ulaw|we"
"we_broadcom_v34_ulaw|broadcom|ATX3;AT+MS=V34|ATX3;AT+MS=V34|$LOOP NET=8000:8000:ulaw|we"
"we_ess_v34_ulaw|ess|ATX3;AT+MS=V34|ATX3;AT+MS=V34|$LOOP NET=8000:8000:ulaw|we"
"we_intel_v34_ulaw|intel|ATX3;AT+MS=V34|ATX3;AT+MS=V34|INTEL_RATE=9600 NET=8000:9600:ulaw|we"
"we_sl_v34_ulaw|smartlink|ATX3;AT+MS=V34|ATX3;AT+MS=34|NET=8000:9600:ulaw|we"
"we_courier_v32b_ulaw|courier|ATX3;AT+MS=V32B|$CV32|$LOOP NET=8000:8000:ulaw|we"
"we_courier_v22b_ulaw|courier|ATX3;AT+MS=V22B|$CV22|$LOOP NET=8000:8000:ulaw|we"
)
run() {
  local name peer pa pb envs dir D A B rc ca data mode
  local -a tap=()
  IFS='|' read -r name peer pa pb envs dir <<< "$1"
  D=$OUT/$name; rm -rf -- "$D" && mkdir -p -- "$D" || return 1
  # dir "we": we are the caller (A) and dial with DIAL=1, since we answer a
  # bare ATD with ERROR; pa is then our AT commands and pb the peer's.
  if [ "$dir" = we ]; then A=$US; B=./half_$peer; envs="$envs DIAL=1"; else A=./half_$peer; B=$US; fi
  if [ "${CAPTURE:-}" = 1 ]; then
    tap=("VPCM_G711_TAP_DIR=$D")
  fi
  ( cd "$T" && env $envs "${tap[@]}" STREAM=10 V90MODEM_VERBOSE=1 ${RT:+MODEM_REALTIME=1} PROTO_B="$pb" LOG_DIR="$D" NETSIM="$T/netsim" \
      timeout 420 nice -n10 ./interop_call "$A" "$B" "$pa" ) > "$D/driver.log" 2>&1
  rc=$?
  echo "$rc" > "$D/rc"
  ca=$(grep -a -o -E '^A: .*CONNECT[^\\]*' "$D/driver.log" | grep -o -E 'CONNECT[^\\]*' | head -1)
  data=$(grep -a -E '^[AB] received' "$D/driver.log" | tr '\n' ' ')
  mode=$(grep -a -o -E 'V\.92 PCM-upstream B1u receiver armed[^,]*, drn=[0-9]+ rate=[0-9]+|B1u locked by decoding|CPd precoder' "$D/modemB.log" 2>/dev/null | sort -u | tr '\n' ';')
  echo "$name rc=$rc A:[$ca] $data | $mode"
  if [ "${CHECK:-}" = 1 ]; then
    if [ "$rc" != 0 ] ||
       ! grep -aqE '^A received [1-9][0-9]*/[1-9][0-9]* ok=True$' "$D/driver.log" ||
       ! grep -aqE '^B received [1-9][0-9]*/[1-9][0-9]* ok=True$' "$D/driver.log"; then
      echo "$name failed bidirectional data check. See $D/driver.log" >&2
      return 1
    fi
    case "$name" in
      agere_v90_ulaw|broadcom_v90_ulaw|hsf_v90_ulaw_minus12)
        if ! grep -aE '\] V(90|34) enter DATA( after B1)?:' "$D/modemB.log" |
             tail -n 1 | grep -qF '] V90 enter DATA'; then
          echo "$name did not reach V.90 data mode. See $D/modemB.log" >&2
          return 1
        fi ;;
      ess_v34_v44_ulaw)
        if ! grep -aqF 'XID negotiated: V.44 P0=3 TX=1024/255/3072 RX=2048/255/6144' "$D/modemB.log" ||
           ! awk '/^B received [0-9]+\// {if ($3+0 > 3072) passed=1} END {exit !passed}' "$D/driver.log"; then
          echo "$name did not exercise the ESS V.44 receive limits. See $D/driver.log" >&2
          return 1
        fi ;;
      ess_v34_3200_31200_ulaw)
        if ! grep -aqE 'V34 enter DATA: rate=[0-9]+ \(MP a2c=31200 ' "$D/modemB.log" ||
           ! grep -aqE '^A: .*CONNECT 31200[^0-9]' "$D/driver.log" ||
           grep -aqF 'restarting Phase 2' "$D/modemB.log"; then
          echo "$name did not connect at 31200 downstream on the first attempt. See $D/modemB.log" >&2
          return 1
        fi ;;
      ess_v34_3200_28800_ulaw)
        if ! grep -aqF 'V34 enter DATA: rate=31200 (MP a2c=28800 c2a=31200;' "$D/modemB.log"; then
          echo "$name did not enter V.34 at 28800 down and 31200 up. See $D/modemB.log" >&2
          return 1
        fi ;;
    esac
  fi
}
export -f run; export OUT T US
selected=$(printf '%s\n' "${rows[@]}" | grep -E "$FILT")
offline_status=0
if [ -n "$selected" ]; then
  printf '%s\n' "$selected" | xargs -P3 -I{} bash -c 'run "$@"' _ {} || offline_status=$?
elif [ "${CHECK:-}" = 1 ]; then
  echo "No offline rows matched $FILT" >&2
  offline_status=1
fi
# Live rows: the peer on a real SIP call through asterisk.net.cryan.nz
# (tools/soak/half_sip_call.py), on a wired rig host.  "live": the peer calls
# v90ras's pilot 2950 and checks PPP through it (LCP, IPCP, echoes, pings).
# "livewe": the peer answers as 2902 and our SIP_V90MODEM (as 2903) calls it
# (tools/soak/wecall_live.sh); both sides check 40 numbered lines.
#   name|peer|peer AT|our AT+MS (livewe)|dir
live_rows=(
"live_courier_v32b|courier|$CV32||live"
"live_courier_v22b|courier|$CV22||live"
"livewe_courier_v32b|courier|$CV32|AT+MS=V32B|livewe"
"livewe_courier_v22b|courier|$CV22|AT+MS=V22B|livewe"
)
SOAK=$(cd "$(dirname "$0")" && pwd)/soak
live() {
  IFS='|' read -r name peer pa ms dir <<< "$1"
  D=$OUT/$name; rm -rf $D; mkdir -p $D
  if [ "$dir" = live ]; then
    res=$(cd $T && python3 -W ignore $SOAK/half_sip_call.py --harness ./half_$peer --at "$pa" \
          --number 2950 --echoes 20 --echo-bytes 100 --out $D 2>&1 | tail -1)
  else
    [ -x "${SIP_V90MODEM:-}" ] || { echo "$name skipped (SIP_V90MODEM unset)"; return; }
    ( cd $T && python3 -W ignore $SOAK/half_sip_call.py --answer --user 2902 --sip-port 5192 \
          --rtp-port 31100 --harness ./half_$peer --at "$pa" --out $D/peer > $D/peer.out 2>&1 ) &
    for _ in $(seq 1 20); do sleep 1; grep -q registered $D/peer.out 2>/dev/null && break; done
    ours=$(BIN=$SIP_V90MODEM $SOAK/wecall_live.sh $D/ours "$ms" 2>&1 | tail -1)
    wait
    res="$ours | peer: $(tail -1 $D/peer.out)"
  fi
  echo "$name $res"
}
if [ -n "${LIVE:-}" ]; then
  for r in "${live_rows[@]}"; do
    echo "$r" | grep -qE "$FILT" && live "$r"
  done
fi
echo MATRIX-DONE
exit "$offline_status"
