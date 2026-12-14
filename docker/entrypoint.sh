#!/bin/bash
set -e
# shellcheck disable=SC1091
source /hunav_ws/src/hunav_sim/docker/hunav_env.sh
exec "$@"
