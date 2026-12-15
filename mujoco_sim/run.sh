#!/bin/bash
set -eu
cd "$(dirname "$0")"
py=${PYTHON:-$HOME/Projects/rl-workspace/.venv/bin/python}
"$py" tools/build_identity.py
exec "$py" tools/run.py "$@"
