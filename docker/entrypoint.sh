#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /tmp/benchmark_ws/install/setup.bash
exec "$@"
