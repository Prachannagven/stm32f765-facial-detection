#!/bin/sh
# Bit-exact check: host C++ detector vs tools/ref_detector.py (raw window hits + grouped faces),
# full pass and a resumable pass sliced into 3-row steps.
# usage: bitexact.sh FD_HOST CASCADE.xml EVAL_DIR
set -e
HOST=$1; XML=$2; DIR=$3
TOOLS=$(dirname "$0")/../tools
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
python3 "$TOOLS/ref_detector.py" "$XML" "$DIR"/*.pgm --raw > "$T/ref.txt"
"$HOST" detect --raw "$DIR"/*.pgm > "$T/host.txt"
"$HOST" detect --raw --slice-rows 3 "$DIR"/*.pgm > "$T/slice.txt" 2>/dev/null
diff -q "$T/ref.txt" "$T/host.txt"
diff -q "$T/ref.txt" "$T/slice.txt"
echo "bit-exact: $(grep -c '^hit' "$T/ref.txt") hits, $(grep -c '^face' "$T/ref.txt") faces, $(grep -c '^image' "$T/ref.txt") images"
