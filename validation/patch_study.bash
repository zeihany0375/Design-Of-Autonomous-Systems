#!/usr/bin/env bash
# Collect moderate random-contact runs for variance identification. Reuse the
# corresponding certified nominal reference trials from the original study.
set -eo pipefail
out="${1:-evidence/raw/patch-study}"
shift || true
for seed in "$@"; do
    case "$seed" in
        445|446|449|902) distance=.5 ;;
        443|444|450|903) distance=1 ;;
        447|448|451|904) distance=2 ;;
        *) echo "Unknown study seed $seed" >&2; exit 2 ;;
    esac
    for condition in reference disturbed; do
        if [[ $condition == reference && $seed -ge 902 ]]; then continue; fi
        dst="$out/straight-$seed-$condition"
        if [[ -s "$dst/check.json" ]]; then continue; fi
        old="evidence/raw/handover/straight-$seed-reference"
        if [[ $condition == reference && -s "$old/check.json" ]]; then
            cp -r "$old" "$dst"
            continue
        fi
        args=()
        if [[ $condition == disturbed ]]; then args=(--random-slip --slip-compliance .5); fi
        python3 validation/live.py straight "$dst" --seed "$seed" --distance "$distance" --profile nominal --motion-noise-per-m 0 --condition "$condition" "${args[@]}" >"$dst.log" 2>&1
        python3 validation/b4/gazebo_motion.py capture-check "$dst" >"$dst/check.json"
        echo "Captured $dst"
    done
done
