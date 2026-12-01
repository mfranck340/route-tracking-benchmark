#!/usr/bin/env bash
# Prepare a local Python environment; large external downloads remain explicit.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
python_bin="${PYTHON_BIN:-python3.10}"
if ! command -v "$python_bin" >/dev/null 2>&1; then
    echo "Python 3.10 is required for the supplied CARLA wheel. Set PYTHON_BIN if needed." >&2
    exit 1
fi
"$python_bin" -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
shopt -s nullglob
wheels=(CARLA/PythonAPI/carla/dist/carla-0.9.16-cp310-*.whl)
if (( ${#wheels[@]} == 1 )); then
    .venv/bin/python -m pip install --no-deps "${wheels[0]}"
else
    echo "Scientific dependencies installed. Install CARLA separately as described in README.md."
fi
echo 'Activate with: source .venv/bin/activate'
