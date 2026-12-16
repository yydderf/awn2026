#!/usr/bin/env bash
# =============================================================================
# fetch_tle.sh -- real Starlink orbits for the LEO backup link.
#
# 1. Downloads the CelesTrak "starlink" TLE group once, to
#    leo/tle/starlink-<UTC date>.tle, and reuses that snapshot afterwards
#    (reproducible results; CelesTrak asks clients not to re-download often).
# 2. Builds leo/leo_trace_real.csv from the newest snapshot with
#    gen_leo_trace.py, keeping satellites at operational altitude (450-600 km:
#    drops satellites still raising their orbit or deorbiting), starting at
#    the snapshot's date so the TLEs are fresh.
#
# Use the trace with:  python3 run_campaign.py main --leo-trace leo/leo_trace_real.csv
#
# Usage:  leo/fetch_tle.sh            # download only if no snapshot exists yet
#         leo/fetch_tle.sh --refresh  # download a new snapshot
# A failed download is a warning, not an error: the synthetic trace still works.
# Called by `setup.sh tle`.
# =============================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DIR="$HERE/tle"
URL='https://celestrak.org/NORAD/elements/gp.php?GROUP=starlink&FORMAT=tle'
ALT_RANGE=(450 600)
TRACE="$HERE/leo_trace_real.csv"

mkdir -p "$DIR"
latest="$(ls "$DIR"/starlink-*.tle 2>/dev/null | sort | tail -n 1 || true)"

if [ -z "$latest" ] || [ "${1:-}" = "--refresh" ]; then
    day="$(date -u +%Y-%m-%d)"
    part="$DIR/.starlink-$day.tle.part"
    if curl -fsSL --retry 3 -A "tle-fetch/1.0" -o "$part" "$URL" && grep -q '^1 ' "$part"; then
        mv "$part" "$DIR/starlink-$day.tle"
        latest="$DIR/starlink-$day.tle"
        echo "downloaded $(grep -c '^1 ' "$latest") Starlink TLEs -> $latest"
    else
        rm -f "$part"
        echo "warning: could not download Starlink TLEs from CelesTrak" >&2
        if [ -z "$latest" ]; then
            echo "warning: no TLE snapshot, skipping the real-orbit trace" >&2
            exit 0
        fi
        echo "warning: keeping the existing snapshot $latest" >&2
    fi
else
    echo "using existing snapshot $latest (--refresh to download a new one)"
fi

if [ -f "$TRACE" ] && [ "$TRACE" -nt "$latest" ]; then
    echo "$TRACE is up to date"
    exit 0
fi
day="$(basename "$latest" .tle)"; day="${day#starlink-}"
python3 "$HERE/gen_leo_trace.py" --tle "$latest" --alt-range "${ALT_RANGE[@]}" \
    --start "${day}T00:00:00" --out "$TRACE"
