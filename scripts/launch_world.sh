#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_environment.sh"

python3 "$PROJECT_ROOT/scripts/check_environment.py" --runtime --assets

# Software rendering is the tested ThinLinc baseline. Set SOFTWARE_RENDERING=0
# to let Gazebo select the available renderer instead.
if [[ "${SOFTWARE_RENDERING:-1}" == 1 ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
fi

exec gz sim "$PROJECT_ROOT/worlds/emergency_two_nurses.sdf" "$@"
