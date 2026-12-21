#!/usr/bin/env bash
# Add disjoint short and long reference/disturbance pairs to the original 1 m study.
set -eo pipefail
out="${1:-evidence/raw/extended}"
mkdir -p "$out"
for seed in 445 446 447 448; do
    distance=0.5
    if ((seed>=447)); then distance=2.0; fi
    for condition in reference disturbed; do
        dst="$out/straight-$seed-$condition"
        if [[ -s $dst/check.json ]]; then continue; fi
        python3 validation/live.py straight "$dst" --profile nominal --motion-noise-per-m 0 --seed "$seed" --distance "$distance" \
            --condition "$condition" >"$dst.log" 2>&1
        python3 validation/b4/gazebo_motion.py capture-check "$dst" >"$dst/check.json"
        echo "Captured $dst"
    done
done
