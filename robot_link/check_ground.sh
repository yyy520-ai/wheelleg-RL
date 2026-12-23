#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
python_bin="${RL_PYTHON:-$PWD/.venv/bin/python}"
if [[ -z "${RL_PYTHON:-}" && ! -x "$python_bin" ]]; then
    python_bin="$HOME/wheelleg/.venv/bin/python"
fi
exec "$python_bin" -m robot_link.ground_control --config "$PWD/ground_config.json" --check --check-seconds 5
