#!/usr/bin/env bash
# Shared setup for the school-lab launch scripts.
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

if [[ ! -r "$ROS_SETUP" ]]; then
    echo "ROS setup not found: $ROS_SETUP" >&2
    echo "Use a Jazzy-equipped CSE machine, or set ROS_SETUP to its setup.bash." >&2
    return 1
fi

# ROS setup scripts may reference unset shell variables.
set +u
source "$ROS_SETUP"
set -u

export GZ_SIM_RESOURCE_PATH="$PROJECT_ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

if [[ "${ROS_DISTRO:-}" != jazzy ]]; then
    echo "Expected ROS 2 Jazzy; found ${ROS_DISTRO:-unset}." >&2
    return 1
fi

if ! command -v gz >/dev/null 2>&1; then
    echo "Gazebo command 'gz' was not found after sourcing ROS." >&2
    return 1
fi
