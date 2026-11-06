#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
exec /home/robot/wheelleg/.venv/bin/python -m robot_link.ground_control --config "$PWD/ground_config.json" --check --check-seconds 5
