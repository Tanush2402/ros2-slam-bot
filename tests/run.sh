#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -Iros2_ws/src/slam_bot/include tests/odometry_test.cpp -o "$tmp/odom"
"$tmp/odom"
g++ -std=c++17 -Wall -Wextra -Werror tests/control_math_test.cpp -o "$tmp/control"
"$tmp/control"
echo 'Odometry and controller host tests passed.'
