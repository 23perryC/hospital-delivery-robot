#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_environment.sh"

python3 "$PROJECT_ROOT/scripts/check_environment.py" --runtime
python3 "$PROJECT_ROOT/scripts/download_assets.py"
python3 "$PROJECT_ROOT/scripts/check_environment.py" --runtime --assets
