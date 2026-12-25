#!/bin/bash
# Opt-in V.42 s-SREJ comparison with independent vendor DSPs.
# Usage: dmodem_srej_soak.sh NEW_OUTPUT_DIR [row_regex]
# DMODEM_TEST, HALF_V90MODEM as in dmodem_matrix.sh; BULK_BYTES=262144,
# JOBS=2. Each matched row runs REJ then s-SREJ using the same nominal
# impairment and payload. Impairment time is from line start, not CONNECT.
set -u
OUT=${1:?usage: $0 NEW_OUTPUT_DIR [row_regex]}
FILTER=${2:-.}
T=${DMODEM_TEST:-/root/D-Modem/build/dsp/test}
US=${HALF_V90MODEM:-$(cd "$(dirname "$0")/.." && pwd)/half_v90modem}
BYTES=${BULK_BYTES:-262144}
JOBS=${JOBS:-2}
[[ $BYTES =~ ^[1-9][0-9]*$ && $JOBS =~ ^[1-9][0-9]*$ ]] || exit 2
[ -x "$US" ] && [ -x "$T/interop_call" ] && [ -x "$T/netsim" ] || {
    echo "Missing modem or D-Modem test binaries" >&2
    exit 2
}
# Never overwrite an earlier run, even if incomplete.
mkdir -p "$(dirname "$OUT")" && mkdir "$OUT" || exit 2
OUT=$(cd "$OUT" && pwd)
US=$(cd "$(dirname "$US")" && pwd)/$(basename "$US")
T=$(cd "$T" && pwd)

rows=(
'ess-ulaw-noise-ab|ess|8000|ulaw|noise|ab'
'ess-alaw-noise-ba|ess|8000|alaw|noise|ba'
'agere-ulaw-noise-ab|agere|8000|ulaw|noise|ab'
'broadcom-ulaw-noise-ba|broadcom|8000|ulaw|noise|ba'
'intel-ulaw-drop|intel|9600|ulaw|drop|both'
)

run_pair() {
    local name peer a_rate law fault direction mode d rc fail=0
    IFS='|' read -r name peer a_rate law fault direction <<< "$1"
    local -a impairment
    if [ "$fault" = noise ]; then
        impairment=(NET_NOISE=12:2500:0:12.025 NET_NOISE_DIR="$direction")
    else
        impairment=(NET_DROP=12:40)
    fi
    for mode in 0 1; do
        d="$OUT/$name-$mode"
        mkdir "$d" || return 1
        (cd "$T" && env ME_V42_SREJ="$mode" NET="$a_rate:8000:$law" \
            NET_LOOP=0.45 INTEL_RATE=9600 "${impairment[@]}" BULK="$BYTES" \
            V90MODEM_VERBOSE=1 MODEM_REALTIME=1 PROTO_B='ATX3;ATS2=255' \
            LOG_DIR="$d" NETSIM="$T/netsim" V42_FRAME_LOG=2 V42_STATS=1 \
            timeout 240 nice -n10 ./interop_call "./half_$peer" "$US" \
            'ATX3;AT+MS=V90;ATS2=255') >"$d/driver.log" 2>&1
        rc=$?
        echo "$rc" >"$d/rc"
        local agreed rej_tx rej_rx srej_tx srej_rx result=PASS
        agreed=$(grep -cF 'XID agreed single-SREJ' "$d/modemB.log" 2>/dev/null || :)
        rej_tx=$(grep -c 'tx S REJ ' "$d/modemB.log" 2>/dev/null || :)
        rej_rx=$(grep -c 'rx S REJ ' "$d/modemB.log" 2>/dev/null || :)
        srej_tx=$(grep -c 'tx S SREJ ' "$d/modemB.log" 2>/dev/null || :)
        srej_rx=$(grep -c 'rx S SREJ ' "$d/modemB.log" 2>/dev/null || :)
        if [ "$rc" != 0 ] ||
           ! grep -aqFx "A received $BYTES/$BYTES ok=True" "$d/driver.log" ||
           ! grep -aqFx "B received $BYTES/$BYTES ok=True" "$d/driver.log" ||
           { [ "$mode" = 1 ] && [ "${agreed:-0}" -eq 0 ]; } ||
           { [ "$mode" = 0 ] && [ "${agreed:-0}" -ne 0 ]; }; then
            result=FAIL
            fail=1
        fi
        # An agreement with no SREJ traffic is a clean-data pass, not
        # evidence that selective recovery was exercised on this call.
        printf '%s-%s %s rc=%s agreed=%s REJ_tx/rx=%s/%s SREJ_tx/rx=%s/%s\n' \
            "$name" "$mode" "$result" "$rc" "${agreed:-0}" "${rej_tx:-0}" "${rej_rx:-0}" \
            "${srej_tx:-0}" "${srej_rx:-0}" | tee "$d/summary"
    done
    return "$fail"
}
export -f run_pair
export OUT T US BYTES
selected=$(printf '%s\n' "${rows[@]}" | grep -E "$FILTER") || {
    echo "No rows matched $FILTER" >&2
    exit 2
}
printf '%s\n' "$selected" | xargs -P "$JOBS" -I{} bash -c 'run_pair "$1"' _ {}
