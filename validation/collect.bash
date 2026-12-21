#!/usr/bin/env bash
# Run from the sourced workspace root, with no other publishers on the same domain.
set -eo pipefail
out="${1:-evidence/raw/motion}"
mkdir -p "$out"
for spec in straight:443 straight:444 rotation:443 curve:443; do
    for condition in reference disturbed; do
        trial="$out/${spec/:/-}-$condition"
        if [[ -f $trial/check.json ]]; then continue; fi
        echo "$trial"
        python3 validation/live.py "${spec%:*}" "$trial" --profile nominal --motion-noise-per-m 0 --seed "${spec#*:}" \
            --condition "$condition" 2>&1 | tee "$trial.log"
        python3 validation/b4/gazebo_motion.py capture-check "$trial" > "$trial/check.json"
    done
done
