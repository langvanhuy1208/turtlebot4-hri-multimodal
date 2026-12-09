#!/usr/bin/env bash
set -eo pipefail
task_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$task_root"
source /opt/ros/humble/setup.bash
source install/setup.bash
exec /usr/bin/python3 scripts/manual_mapping_session.py "$@"
