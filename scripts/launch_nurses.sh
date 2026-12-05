#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_environment.sh"

python3 "$PROJECT_ROOT/scripts/check_environment.py" --runtime --assets
if [[ ! -t 0 ]]; then
    echo "Run this script in a terminal. Use Ctrl+C to stop the nurses." >&2
    exit 1
fi

echo "Open the hospital world first, then press Play in Gazebo."
echo "Use Gazebo Pause/Play to pause or resume. Ctrl+C stops the nurses."
echo "Restart this script to reset both nurse routes."
exec python3 "$PROJECT_ROOT/scripts/two_nurse_routes.py" "$@"
