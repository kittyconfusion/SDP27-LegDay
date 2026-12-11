#!/bin/sh
# Replay one held-out synthetic take through the exported model on this computer.
set -eu
cd "$(dirname "$0")/.."
label=${1:-STAIRUP}
demo=${2:-recordings/mdr-demo}
host=$(rustc +stable -vV | awk '/^host:/{print $2}')
if [ ! -f "$demo/data/heldout/$label/S0000001.Q6B" ]; then
    echo "No held-out take for $label under $demo/data/heldout" >&2
    exit 1
fi
exec cargo +stable run --quiet --locked --offline --release --target "$host" \
    -p legday-classifier --example replay-frames -- "$demo/data/heldout/$label/S0000001.Q6B" \
    --model "$demo/run/model.ldm" --golden "$demo/run/golden.bin" --no-pressure
