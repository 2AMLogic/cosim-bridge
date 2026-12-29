#!/bin/sh
# Time the delta-sigma example at doubling run lengths, one run at a time.
#
#   docs/notes/run-length-cost/measure.sh OUT_DIR BINARY [BINARY ...]
#
# Each BINARY is a release build of `cosim-bridge`. Rows go to stdout as
# tab-separated values. With several binaries their bundles are compared byte
# for byte with the first one's, and a difference stops the script. REPEATS
# (3) and CLOCKS ("32 64 128 256") can be set in the environment. Needs GNU
# date, /proc/loadavg, ngspice, iverilog, vvp and a C compiler.
set -eu
[ $# -ge 2 ] || { echo "usage: $0 OUT_DIR BINARY [BINARY ...]" >&2; exit 2; }
example=$(cd "$(dirname "$0")/../../../cosim-bridge/examples/delta_sigma" && pwd)
mkdir -p "$1"
work=$(cd "$1" && pwd)
shift
printf 'clocks\trepeat\tbinary\twall_s\tload1\tcommits\tcrossings\treplays\n'
for repeat in $(seq "${REPEATS:-3}"); do
    for clocks in ${CLOCKS:-32 64 128 256}; do
        manifest="$work/manifest-$clocks.toml"
        sed "s/^stop_time = .*/stop_time = $((10 * clocks + 5))/" \
            "$example/manifest.toml" >"$manifest"
        first=
        index=0
        for binary in "$@"; do
            # Numbered: two builds often share a name.
            index=$((index + 1))
            out="$work/$clocks-$index-$(basename "$binary")"
            load=$(cut -d' ' -f1 /proc/loadavg)
            start=$(date +%s.%N)
            report=$("$binary" run "$manifest" \
                --inventory "$example/inventory.json" --top modulator \
                --verilog "$example/modulator.v" --spice "$example/plant.cir" \
                --out "$out")
            end=$(date +%s.%N)
            count() { printf '%s' "$report" | sed "s/.*\"$1\":\([0-9]*\).*/\1/"; }
            printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$clocks" "$repeat" \
                "$(basename "$binary")" \
                "$(awk "BEGIN { printf \"%.2f\", $end - $start }")" "$load" \
                "$(count commits)" "$(count crossings)" "$(count replays)"
            if [ -z "$first" ]; then
                first=$out
            else
                for file in trace.vcd trace.raw summary.json; do
                    cmp "$first/$file" "$out/$file" >&2
                done
            fi
        done
    done
done
