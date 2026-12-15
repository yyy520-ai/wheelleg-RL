#!/usr/bin/env bash
# One current overnight run; training, independent holdout, export and packaging.
set -euo pipefail
drive_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$drive_root"
drive_label=pd-dance
drive_init=(--init-run checkpoints/latest)
for drive_arg in "$@"; do
    if [[ "$drive_arg" == --from-scratch || "$drive_arg" == --init-run || "$drive_arg" == --init-run=* ]]; then drive_init=(); fi
done
drive_run="outputs/wheelleg-ppo/$drive_label-$(date +%Y%m%d-%H%M%S)"
trap 'echo "NIGHT_FAILED: inspect the preceding error; no completed package confirmed." >&2' ERR
echo "NIGHT_RUN $drive_run"
./scripts/rl.sh train-length \
  --run-dir "$drive_run" \
  "${drive_init[@]}" \
  --device cuda --history-frames 5 \
  --dance-training \
  --robust \
  --steps 16777216 --envs 8 --n-steps 2048 --batch-size 256 \
  --learning-rate 0.00006 \
  --wheel-std-start 0.03 --wheel-std-end 0.01 \
  --max-speed 0.15 --max-yaw-rate 0.5 \
  --rc-channel 1 --rc-sign 1 --yaw-rc-channel 0 --yaw-rc-sign 1 \
  --episode-seconds 30 \
  --eval-interval 1048576 --eval-episodes 4 --eval-envs 4 \
  --holdout-episodes 16 \
  --export-on-complete --export-validation-episodes 4 "$@"
