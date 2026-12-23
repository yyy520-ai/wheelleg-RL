#!/usr/bin/env bash
# One current overnight run; training, independent holdout, export and packaging.
set -euo pipefail
drive_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$drive_root"
drive_label=v3
drive_init=(--from-scratch)
drive_preset=()
for drive_arg in "$@"; do
    if [[ "$drive_arg" == --from-scratch || "$drive_arg" == --init-run || "$drive_arg" == --init-run=* ]]; then drive_init=(); fi
    if [[ "$drive_arg" == --arc-precision || "$drive_arg" == --restart-training || "$drive_arg" == --dwell-training ]]; then
        drive_preset=(--steps 8388608 --batch-size 1024 --max-train-hours 6
                      --learning-rate 0.00006 --final-learning-rate 0.000008
                      --wheel-std-start 0.006 --wheel-std-end 0.0025
                      --gae-lambda 0.994 --target-kl 0.01
                      --eval-interval 2097152 --eval-episodes 8 --eval-envs 8
                      --seed 2026121902 --eval-seed 228000 --holdout-seed 229000)
    fi
done
if [[ " $* " == *" --dwell-training "* ]]; then
    drive_preset+=(--steps 2097152 --max-train-hours 2.5 --eval-interval 1048576
                   --wheel-std-start 0.003 --wheel-std-end 0.001
                   --seed 2026122002 --eval-seed 246000 --holdout-seed 247000)
elif [[ " $* " == *" --restart-training "* ]]; then
    drive_preset+=(--steps 2097152 --max-train-hours 2.5 --eval-interval 1048576
                   --seed 2026122001 --eval-seed 236000 --holdout-seed 237000)
fi
drive_run="outputs/wheelleg-ppo/$drive_label-$(date +%Y%m%d-%H%M%S)"
trap 'echo "NIGHT_FAILED: inspect the preceding error; no completed package confirmed." >&2' ERR
echo "NIGHT_RUN $drive_run"
./scripts/rl.sh train-length \
  --run-dir "$drive_run" \
  "${drive_init[@]}" \
  --device cuda --history-frames 5 \
  --parking-training \
  --robust \
  --steps 16777216 --envs 8 --n-steps 2048 --batch-size 256 \
  --learning-rate 0.00006 \
  --wheel-std-start 0.03 --wheel-std-end 0.01 \
  --max-speed 0.15 --max-yaw-rate 0.5 \
  --rc-channel 1 --rc-sign 1 --yaw-rc-channel 0 --yaw-rc-sign 1 \
  --episode-seconds 30 \
  --eval-interval 1048576 --eval-episodes 4 --eval-envs 4 \
  --holdout-episodes 16 \
  --export-on-complete --export-validation-episodes 4 "${drive_preset[@]}" "$@"
