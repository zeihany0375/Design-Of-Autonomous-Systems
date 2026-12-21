#!/usr/bin/env bash
# From workspace root, after validation/handover.py has passed all checks.
set -eo pipefail
root="$PWD/evidence/raw"
archive="$PWD/evidence/recordings/MCT443s-motion.tar.gz"
mkdir -p "$(dirname "$archive")"
test -s "$root/handover/heldout/comparison.csv"
staging=$(mktemp -d "$root/export-XXXXXX")
trap 'rm -rf -- "$staging"' EXIT
mkdir -p "$staging/validation/b4" "$staging/src/mct443s_navigation"
cp -r "$root/handover" "$staging/"
cp docs/HANDOVER.md "$staging/README.md"
cp validation/b4/{gazebo_motion,motion_noise,run}.py "$staging/validation/b4/"
cp -r src/mct443s_navigation/mct443s_navigation "$staging/src/mct443s_navigation/"
cd "$staging"
find . -type f ! -name SHA256SUMS ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0 sha256sum >SHA256SUMS
tar --exclude=__pycache__ -czf "$archive" README.md SHA256SUMS handover src validation
echo "$archive"
