#!/usr/bin/env bash
# Reuse an existing Conda environment without changing the caller's shell.
set -euo pipefail
rl_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
rl_command="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
if [[ -n "${RL_PYTHON:-}" ]]; then
    rl_python="$RL_PYTHON"
elif [[ ( "$rl_command" == train || "$rl_command" == train-length ) && -x "$rl_root/.venv-gpu/bin/python" ]]; then
    rl_python="$rl_root/.venv-gpu/bin/python"
else
    rl_conda="${CONDA_EXE:-}"
    if [[ -z "$rl_conda" ]]; then
        rl_conda="$(command -v conda || true)"
    fi
    if [[ -z "$rl_conda" && -x "$HOME/miniconda3/bin/conda" ]]; then
        rl_conda="$HOME/miniconda3/bin/conda"
    fi
    if [[ -z "$rl_conda" ]]; then
        echo 'Conda not found. Set RL_PYTHON=/absolute/path/to/python.' >&2
        exit 1
    fi
    rl_conda_base="$("$rl_conda" info --base)"
    rl_python="$rl_conda_base/envs/${RL_CONDA_ENV:-ma}/bin/python"
fi
if [[ ! -x "$rl_python" ]]; then
    echo "Python not found: $rl_python. Set RL_PYTHON or RL_CONDA_ENV." >&2
    exit 1
fi
export PYTHONNOUSERSITE=1
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export MKL_NUM_THREADS="${MKL_NUM_THREADS:-1}"
# The shell may have sourced ROS 2 for Python 3.10; this project uses Python 3.12.
export PYTHONPATH="$rl_root"
export MPLCONFIGDIR="${MPLCONFIGDIR:-$rl_root/outputs/.matplotlib}"
cd -- "$rl_root"
case "$rl_command" in
    watch|evaluate) exec "$rl_python" -m "wheelleg_rl.$rl_command" "$@" ;;
    train|train-length) exec "$rl_python" -m wheelleg_rl.train_length "$@" ;;
    export) exec "$rl_python" -m wheelleg_rl.export_policy "$@" ;;
    python) exec "$rl_python" "$@" ;;
    help|-h|--help)
        echo "Using: $rl_python"
        echo 'Usage: scripts/rl.sh {watch|evaluate|train|train-length|export|python} [arguments]'
        echo 'Examples: scripts/rl.sh watch; scripts/rl.sh evaluate --episodes 30'
        ;;
    *) echo "Unknown command: $rl_command" >&2; exit 2 ;;
esac
