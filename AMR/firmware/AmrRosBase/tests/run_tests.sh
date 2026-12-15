#!/usr/bin/env bash
# Offline only. Does not open serial, upload, or send ROS commands.
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
for suite in safety angle imu tx; do
  g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=undefined \
    -fno-sanitize-recover=all "tests/test_${suite}.cpp" -o "$build/$suite"
  "$build/$suite"
done
for suite in sketch zero_diagnostics; do
  g++ -std=c++17 -Wall -Wextra -Werror -Wno-misleading-indentation \
    -fsanitize=address,undefined -fno-sanitize-recover=all -Itests/native \
    "tests/test_${suite}.cpp" -o "$build/$suite"
  "$build/$suite"
done
python3 -m unittest discover -s tests -p 'test_*.py'
python3 -m py_compile tools/*.py
