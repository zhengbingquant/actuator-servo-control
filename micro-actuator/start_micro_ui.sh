#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [[ ! -x ".venv/bin/python" ]]; then
  echo "Setting up Python virtual environment..."
  if command -v uv >/dev/null 2>&1; then
    uv venv .venv
    uv pip install --python .venv/bin/python -r requirements.txt
  else
    python3 -m venv .venv
    .venv/bin/pip install -r requirements.txt
  fi
fi

set +e
.venv/bin/python app.py --host 127.0.0.1 --port 5050 --open "$@"
STATUS=$?
set -e

if [[ $STATUS -ne 0 ]]; then
  echo ""
  echo "Micro Actuator Servo Studio exited with status $STATUS."
  read -r -p "Press Enter to close..."
fi
exit $STATUS
