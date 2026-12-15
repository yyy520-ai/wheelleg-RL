#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
exec "$PWD/.venv/bin/python" -m robot_link.ground_control --config "$PWD/ground_config.json" --check --check-seconds 5
