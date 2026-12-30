#!/usr/bin/env bash
# Use the native CourierEmu library and this repo's actual engine executable.
# Usage: run.sh ROM DSP_ROM MODE out|in BYTES NEW_OUTPUT_DIR [DELAY_MS [SECONDS]]
set -euo pipefail
if (( $# < 6 || $# > 8 )); then
    echo "usage: $0 ROM DSP_ROM MODE out|in BYTES NEW_OUTPUT_DIR [DELAY_MS [SECONDS]]" >&2
    exit 2
fi
case "${COURIER_PEER_LAW:-ulaw}" in
    ulaw|alaw) ;;
    *) echo "COURIER_PEER_LAW must be ulaw or alaw" >&2; exit 2 ;;
esac
export COURIER_PEER_LAW="${COURIER_PEER_LAW:-ulaw}"
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
emu="${COURIER_EMU_ROOT:-$root/../courier-emu}"
emu="$(cd "$emu" && pwd)"
engine="${ENGINE_PEER:-$root/v90_engine_peer}"
abspath() { (cd "$(dirname "$1")" && printf '%s/%s\n' "$PWD" "$(basename "$1")"); }
rom="$(abspath "$1")"
dsp="$(abspath "$2")"
engine="$(abspath "$engine")"
out="$6"
for file in "$rom" "$dsp" "$engine" "$emu/courieremulib/build/libcourieremulib.a"; do
    test -f "$file" || { echo "missing $file" >&2; exit 2; }
done
mkdir "$out"
out="$(cd "$out" && pwd)"
# The existing native fixture uses the bridge interface; direct the bridge
# to the current engine, not an embedded snapshot of v90modem inside 86Box.
"${CXX:-c++}" -std=c++17 -O2 -I"$here" -I"$root/spandsp-master/src" \
    $(pkg-config --cflags libtiff-4) "$emu/tools/86box_call_smoke/pcm_call.cpp" \
    "$emu/courieremulib/build/libcourieremulib.a" -lpthread -o "$out/pcm_call"
cd "$out"
export ENGINE_PEER="$engine"
# Keep legacy phase captures separate in concurrent calls.
export ME_DUMP_DIR="${ME_DUMP_DIR:-$out}"
export PCM_CALL_TRACE=1
# The ordinary default is intentional; no implicit SmartLink workaround.
./pcm_call "$rom" "$dsp" "$3" "$4" "$5" "${7:-0}" "${8:-75}" 2>trace.log | tee result.log

# A byte-exact call that negotiated a fallback is useful evidence, but must
# not silently count as qualification of the requested PCM standard.
case "$3" in
    v90|v92)
        mode="$(printf '%s' "$3" | tr '[:lower:]' '[:upper:]')"
        if ! grep -Eq "^PASS .*\[CONNECT [^]]*/$mode/" result.log; then
            echo "Courier did not report $mode" >&2; exit 1
        fi
        negotiated="$(grep -E "\] $mode enter DATA after B1: upstream=[0-9]+ downstream=[0-9]+" engine.log | tail -n 1 || true)"
        if [[ -z "$negotiated" ]]; then
            echo "Engine did not report $mode data mode" >&2; exit 1
        fi
        echo "$negotiated" | tee negotiated.log
        # CONNECT and the last full B1 train do not describe an in-data
        # rate change. Preserve the actual accepted rate history separately.
        grep -E "\] $mode enter DATA after B1: upstream=[0-9]+ downstream=[0-9]+|\] V92 9\.8 reneg complete: upstream=[0-9]+ downstream=[0-9]+|\] V\.90 9\.6 rate renegotiation [0-9]+: (upstream|downstream) [0-9]+ -> [0-9]+ bps" \
            engine.log > rate-history.log
        ;;
esac
