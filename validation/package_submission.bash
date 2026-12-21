#!/usr/bin/env bash
# Build a self-contained source submission after refreshing the handover.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
python3 validation/verify_submission.py
root=$PWD
mkdir -p "$root/evidence/raw"
touch "$root/evidence/raw/COLCON_IGNORE"
staging=$(mktemp -d "$root/evidence/raw/submission-XXXXXX")
trap 'rm -rf -- "$staging"' EXIT
kit="$staging/MCT443s-simulation"
mkdir -p "$kit/evidence/raw"
tar --exclude=__pycache__ --exclude=.pytest_cache --exclude='*.pyc' --exclude=evidence/raw \
    --exclude=validation/raw -cf - README.md FINAL_REPORT.md run_simulation.txt setup_integration.bash \
    demo.bash docs src URDF_Files_Autonomous validation .task2_scene_clock/{build.bash,src} evidence \
    | tar -C "$kit" -xf -
cp evidence/raw/COLCON_IGNORE "$kit/evidence/raw/"
cd "$kit"
find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
tar -C "$staging" -czf "$staging/MCT443s-final.tar.gz" MCT443s-simulation
mv "$staging/MCT443s-final.tar.gz" "$root/"
cd "$root"
sha256sum MCT443s-final.tar.gz
